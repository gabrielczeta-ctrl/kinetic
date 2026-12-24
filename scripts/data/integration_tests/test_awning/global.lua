-- AWNING-01: on 17 December the player lay on the arena's cloth and got up 28 times in a minute, falling each time.
-- Finds the steepest and the downward-facing surfaces of the arena, knocks the player out on them and counts get-ups.
local core = require('openmw.core')
local ragdoll = require('openmw.ragdolltest')
local testing = require('testing_util')
local util = require('openmw.util')
local world = require('openmw.world')
local found
local function wait(seconds, each)
    local start = core.getSimulationTime()
    while core.getSimulationTime() - start < seconds do if each then each() end coroutine.yield() end
end
testing.registerGlobalTest('AWNING-01 knocked out on steep cloth', function()
    local player = world.players[1]
    player:teleport('KINETIC Duel Arena', util.vector3(0, 0, -400), { onGround = true })
    wait(1.5)
    player:sendEvent('awningHealth', { value = 5000 })
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPowered(player, true)
    wait(1)
    player:sendEvent('awningScan', { x0 = -1500, x1 = 1500, y0 = -1500, y1 = 1500, step = 50, top = 900, bottom = -600 })
    local deadline = core.getRealTime() + 15
    while not found and core.getRealTime() < deadline do coroutine.yield() end
    testing.expect(found and #found > 0, 'no steep surface in the arena')
    -- The loop's own surface read 171.712 degrees (normal z -0.9895) in the play log.
    local cloth = {}
    for _, f in ipairs(found) do if math.abs(f.nz + 0.9895) < 0.002 then cloth[#cloth + 1] = f end end
    testing.expect(#cloth > 0, 'no surface with the tilt of the play log')
    found = cloth
    table.sort(found, function(a, b) return a.nz < b.nz end)
    print(string.format('AWNING-01 surfaces=%d', #found))
    for i = 1, math.min(#found, 200), math.max(1, math.floor(math.min(#found, 200) / 20)) do
        local f = found[i]
        print(string.format('AWNING-01 surface %d at %.0f,%.0f,%.0f nz=%.2f', i, f.x, f.y, f.z, f.nz))
    end
    -- Spread picks: the most inverted ones and some steep ones, at least 250 apart.
    local picks = {}
    for _, f in ipairs(found) do
        local far = true
        for _, p in ipairs(picks) do if (p.x - f.x) ^ 2 + (p.y - f.y) ^ 2 < 250 ^ 2 then far = false end end
        if far and #picks < 6 then picks[#picks + 1] = f end
    end
    local worst = 0
    for i, f in ipairs(picks) do
        player:teleport('KINETIC Duel Arena', util.vector3(0, 0, -400), { onGround = true })
        wait(2.5)
        player:teleport('KINETIC Duel Arena', util.vector3(f.x, f.y, f.z + 8))
        wait(1.2)
        player:sendEvent('awningFatigue', { value = -50 })
        wait(0.6)
        player:sendEvent('awningFatigue', { value = 300 })
        local rises, was, standing, modes = 0, '', 0, {}
        wait(14, function()
            local s = ragdoll.getState(player)
            local m = s and s.controller and s.controller.mode or 'none'
            if m ~= was then
                if m == 'getting_up' or m == 'gettingUp' then rises = rises + 1 end
                modes[#modes + 1] = m
                if rises == 1 and (m == 'getting_up' or m == 'blend_back') then
                    -- Height of every body part over the cloth: below 0 hangs through it.
                    local over = {}
                    for _, b in ipairs(s.bodies or {}) do
                        local c = b.centerOfMass
                        local plane = f.z - (f.nx * (c.x - f.x) + f.ny * (c.y - f.y)) / f.nz
                        over[#over + 1] = string.format('%s:%.0f', b.name, c.z - plane)
                    end
                    print(string.format('AWNING-01 over pick=%d %s %s', i, m, table.concat(over, ' ')))
                end
            end
            was = m
            standing = m == 'standing' and standing + 1 or 0
        end)
        local p = player.position
        print(string.format('AWNING-01 pick=%d at %.0f,%.0f,%.0f nz=%.2f rises=%d end=%s standing_frames=%d moved=%.0f,%.0f,%.0f modes=%s',
            i, f.x, f.y, f.z, f.nz, rises, was, standing, p.x, p.y, p.z, table.concat(modes, '>'):sub(1, 300)))
        worst = math.max(worst, rises)
    end
    ragdoll.setPowered(player, false)
    testing.expect(worst <= 4, string.format('%d get-ups in a row at one place', worst))
end)
-- TOUCH-01: a touch scroll let go out of reach stays in the palm and lands when the hand gets there. It used to
-- lose the enchantment's effects (12-17).
testing.registerGlobalTest('TOUCH-01 a late scroll touch lands', function()
    local types = require('openmw.types')
    local scroll
    for _, record in ipairs(types.Book.records) do
        local enchant = record.enchant and core.magic.enchantments.records[record.enchant]
        if enchant and record.isScroll then
            for _, e in ipairs(enchant.effects) do
                if e.range == core.magic.RANGE.Touch and (e.id == 'firedamage' or e.id == 'frostdamage'
                    or e.id == 'shockdamage' or e.id == 'damagehealth') then scroll = scroll or record.id end
            end
        end
    end
    testing.expect(scroll, 'no touch scroll in the game data')
    local player = world.players[1]
    local floor = util.vector3(600, -900, 0) -- clear of the practice pair
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    player:teleport('OpenMW Ragdoll Test Floor', floor, { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(1)
    world.createObject(scroll, 5):moveInto(types.Actor.inventory(player))
    ragdoll.setPowered(player, true)
    wait(1)
    local draft = types.NPC.createRecordDraft({ template = types.NPC.record(player), name = 'TOUCH-01 target',
        isEssential = false, isPersistent = false, isRespawning = false })
    local lost = {}
    for _, gap in ipairs({ 60, 230 }) do
        player:teleport('OpenMW Ragdoll Test Floor', floor, { onGround = true, rotation = util.transform.rotateZ(0) })
        local victim = world.createObject(world.createRecord(draft).id)
        victim:teleport('OpenMW Ragdoll Test Floor', player.position + util.vector3(0, gap, 0),
            { onGround = true, rotation = util.transform.rotateZ(math.pi) })
        wait(0.5)
        ragdoll.setPowered(victim, true)
        -- Drawing the hand drops the first choice: chosen again once the hand is up.
        for _ = 1, 2 do
            player:sendEvent('touchReady', { item = scroll })
            wait(1.2)
        end
        local before = types.Actor.stats.dynamic.health(victim).current
        ragdoll.prepareMouseInput()
        -- A click may only ready the hand: click until a scroll is used up.
        local had = types.Actor.inventory(player):countOf(scroll)
        for _ = 1, 4 do
            ragdoll.injectMouseInput(0, 0, true, 1)
            wait(0.2)
            ragdoll.injectMouseInput(0, 0, false, 1)
            local start = core.getSimulationTime()
            while types.Actor.inventory(player):countOf(scroll) == had and core.getSimulationTime() - start < 2 do
                coroutine.yield()
            end
            if types.Actor.inventory(player):countOf(scroll) < had then break end
        end
        testing.expect(types.Actor.inventory(player):countOf(scroll) < had, 'the scroll was never cast')
        if gap > 100 then player:sendEvent('touchWalk', { value = 1 }) end
        wait(1.6)
        player:sendEvent('touchWalk', { value = 0 })
        wait(1.5)
        local names = {}
        for _, s in pairs(types.Actor.activeSpells(victim)) do names[#names + 1] = tostring(s.name) end
        lost[#lost + 1] = before - types.Actor.stats.dynamic.health(victim).current
        print(string.format('TOUCH-01 target=' .. tostring(victim) .. ' scroll=%s gap=%d health_lost=%.1f active=%s left=%d', scroll, gap, lost[#lost],
            table.concat(names, '|'), types.Actor.inventory(player):countOf(scroll)))
        ragdoll.setPowered(victim, false)
        victim:remove()
        wait(0.3)
    end
    testing.expect(lost[2] > 0, 'the late touch did nothing')
end)
-- TARGET-01: the lock key (V) finds the foe, keeps the player turned to it, curves the side-steps round it, changes foe
-- on a flick, takes the next one when the foe dies and lets go on a second press.
testing.registerGlobalTest('TARGET-01 the target key', function()
    local types = require('openmw.types')
    local player = world.players[1]
    local cell, floor = 'OpenMW Ragdoll Test Floor', util.vector3(600, -900, 0)
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    player:teleport(cell, floor, { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(1)
    ragdoll.setPowered(player, true)
    local draft = types.NPC.createRecordDraft({ template = types.NPC.record(player), name = 'TARGET-01 foe',
        isEssential = false, isPersistent = false, isRespawning = false })
    local record = world.createRecord(draft)
    local foes = {}
    for i, at in ipairs({ util.vector3(110, 190, 0), util.vector3(-260, 250, 0) }) do
        foes[i] = world.createObject(record.id)
        foes[i]:teleport(cell, player.position + at, { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    end
    wait(0.5)
    for _, foe in ipairs(foes) do ragdoll.setPowered(foe, true) end
    wait(1)
    local function off(foe)
        local d = foe.position - player.position
        local a = math.deg(math.atan2(d.x, d.y) - player.rotation:getYaw())
        return (a + 180) % 360 - 180, math.sqrt(d.x ^ 2 + d.y ^ 2), math.deg(math.atan2(d.x, d.y))
    end
    local failures = {}
    local function note(name, ok, text)
        print(string.format('TARGET-01 %s %s %s', ok and 'ok ' or 'BAD', name, text))
        if not ok then failures[#failures + 1] = name end
    end
    local before = off(foes[1])
    ragdoll.pressTargetLock()
    wait(1)
    local a, gap = off(foes[1])
    note('lock', ragdoll.targetLockState().locked and math.abs(a) < 5, string.format('off %.1f -> %.1f gap %.0f', before, a, gap))
    for _, dir in ipairs({ 1, -1 }) do
        local _, g0, b0 = off(foes[1])
        player:sendEvent('touchWalk', { value = 0, side = dir })
        local worst = 0
        wait(1.5, function() worst = math.max(worst, math.abs((off(foes[1])))) end)
        player:sendEvent('touchWalk', { value = 0 })
        wait(0.6)
        local _, g1, b1 = off(foes[1])
        note('strafe', worst < 12, string.format('side %d gap %.0f -> %.0f round %.0f deg worst off %.1f', dir, g0, g1,
            (b1 - b0 + 180) % 360 - 180, worst))
    end
    for step = 1, 4 do
        local _, g0, b0 = off(foes[1])
        player:sendEvent('touchWalk', { value = 0, side = 1 })
        wait(0.05)
        ragdoll.dodge(player)
        wait(0.15)
        player:sendEvent('touchWalk', { value = 0 })
        local worst = 0
        wait(1.4, function() worst = math.max(worst, math.abs((off(foes[1])))) end)
        local a1, g1, b1 = off(foes[1])
        note('sidestep', math.abs(g1 - g0) < 35, string.format('%d gap %.0f -> %.0f round %.0f deg worst off %.1f end off %.1f',
            step, g0, g1, (b1 - b0 + 180) % 360 - 180, worst, a1))
    end
    ragdoll.prepareMouseInput()
    local o2 = off(foes[2])
    for _ = 1, 4 do ragdoll.injectMouseInput(o2 > 0 and 90 or -90, 0, false, 1) coroutine.yield() end
    wait(1.2)
    note('flick', math.abs((off(foes[2]))) < 6, string.format('second foe off %.1f -> %.1f', o2, (off(foes[2]))))
    local near = math.abs((off(foes[2]))) < 6 and 2 or 1
    ragdoll.triggerDeath(foes[near])
    foes[near]:sendEvent('Died')
    wait(2)
    note('death', true, string.format('locked=%s reason=%s other foe off %.1f', tostring(ragdoll.targetLockState().locked),
        tostring(ragdoll.targetLockState().lastReason), (off(foes[3 - near]))))
    if not ragdoll.targetLockState().locked then ragdoll.pressTargetLock() wait(0.5) end
    ragdoll.pressTargetLock()
    wait(0.3)
    note('release', not ragdoll.targetLockState().locked, tostring(ragdoll.targetLockState().lastReason))
    testing.expect(#failures == 0, table.concat(failures, ', '))
end)
-- TARGET-02: casting a self spell with another actor in front keeps the lock; a touch spell at that actor drops it.
testing.registerGlobalTest('TARGET-02 self spell holds lock, touch releases', function()
    local types = require('openmw.types')
    local selfSpell, touchSpell
    local selfWanted = { restorehealth = true, shield = true, sanctuary = true, fortifyhealth = true, restorefatigue = true }
    local touchWanted = { firedamage = true, frostdamage = true, shockdamage = true, damagehealth = true }
    for _, record in ipairs(core.magic.spells.records) do
        local isSpell = (not core.magic.SPELL_TYPE) or record.type == core.magic.SPELL_TYPE.Spell
        if isSpell and record.cost > 0 and record.cost <= 25 and #record.effects > 0 then
            local allSelf, allTouch, goodSelf, goodTouch = true, true, false, false
            for _, e in ipairs(record.effects) do
                if e.range ~= core.magic.RANGE.Self then allSelf = false end
                if e.range ~= core.magic.RANGE.Touch then allTouch = false end
                if selfWanted[e.id] then goodSelf = true end
                if touchWanted[e.id] then goodTouch = true end
            end
            if allSelf and goodSelf and not selfSpell then selfSpell = record.id end
            if allTouch and goodTouch and not touchSpell then touchSpell = record.id end
        end
    end
    testing.expect(selfSpell and touchSpell, 'missing self or touch spell in game data')
    local player = world.players[1]
    local cell, floor = 'OpenMW Ragdoll Test Floor', util.vector3(600, -900, 0)
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    player:teleport(cell, floor, { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(1)
    ragdoll.setPowered(player, true)
    local draft = types.NPC.createRecordDraft({ template = types.NPC.record(player), name = 'TARGET-02 foe',
        isEssential = false, isPersistent = false, isRespawning = false })
    local record = world.createRecord(draft)
    local foe1 = world.createObject(record.id)
    foe1:teleport(cell, player.position + util.vector3(0, 260, 0), { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    wait(0.5)
    ragdoll.setPowered(foe1, true)
    wait(1)
    ragdoll.pressTargetLock()
    wait(0.8)
    local st0 = ragdoll.targetLockState()
    print(string.format('TARGET-02 lock locked=%s targetId=%s', tostring(st0.locked), tostring(st0.targetId)))
    testing.expect(st0.locked and st0.targetId and st0.targetId ~= '', 'initial lock failed or empty targetId')
    local foe2 = world.createObject(record.id)
    foe2:teleport(cell, player.position + util.vector3(0, 55, 0), { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    wait(0.5)
    ragdoll.setPowered(foe2, true)
    wait(0.8)
    local function castSelected(spellId)
        for _ = 1, 2 do
            player:sendEvent('targetSpellReady', { spell = spellId })
            wait(0.8)
        end
        local before = types.Actor.stats.dynamic.magicka(player).current
        ragdoll.prepareMouseInput()
        for _ = 1, 4 do
            ragdoll.injectMouseInput(0, 0, true, 1)
            wait(0.25)
            ragdoll.injectMouseInput(0, 0, false, 1)
            local start = core.getSimulationTime()
            while types.Actor.stats.dynamic.magicka(player).current >= before and core.getSimulationTime() - start < 2.2 do
                coroutine.yield()
            end
            if types.Actor.stats.dynamic.magicka(player).current < before then break end
        end
        wait(1.0)
        return before - types.Actor.stats.dynamic.magicka(player).current
    end
    local selfSpent = castSelected(selfSpell)
    local stSelf = ragdoll.targetLockState()
    print(string.format('TARGET-02 self spell=%s spent=%.1f locked=%s targetId=%s reason=%s',
        selfSpell, selfSpent, tostring(stSelf.locked), tostring(stSelf.targetId), tostring(stSelf.lastReason)))
    local touchSpent = castSelected(touchSpell)
    local stTouch = ragdoll.targetLockState()
    print(string.format('TARGET-02 touch spell=%s spent=%.1f locked=%s targetId=%s reason=%s',
        touchSpell, touchSpent, tostring(stTouch.locked), tostring(stTouch.targetId), tostring(stTouch.lastReason)))
    if ragdoll.targetLockState().locked then ragdoll.pressTargetLock() end
    ragdoll.setPowered(foe1, false)
    ragdoll.setPowered(foe2, false)
    foe1:remove()
    foe2:remove()
    ragdoll.setPowered(player, false)
    wait(0.3)
    testing.expect(selfSpent > 0, 'self spell did not cast')
    testing.expect(stSelf.locked and stSelf.targetId == st0.targetId, 'self spell dropped or changed lock')
    testing.expect(touchSpent > 0, 'touch spell did not cast')
    testing.expect(not stTouch.locked, 'touch spell at second actor did not release lock')
end)
-- NPCWEAP-01: enemies fighting each other with the weapon classes no NPC test covered.
for _, weapon in ipairs({ 'steel mace', 'steel war axe', 'iron shortsword', 'iron club', 'steel dagger' }) do
    testing.registerGlobalTest('NPCWEAP-01 two enemies with ' .. weapon, function()
        local types = require('openmw.types')
        local player = world.players[1]
        local cell, floor = 'OpenMW Ragdoll Test Floor', util.vector3(600, -900, 0)
        require('openmw.interfaces').RagdollDev.autoDuel(false)
        player:teleport(cell, floor, { onGround = true, rotation = util.transform.rotateZ(0) })
        wait(1)
        ragdoll.setAutomaticRecovery(true)
        local pair = {}
        for i, side in ipairs({ -1, 1 }) do
            local record = world.createRecord(types.NPC.createRecordDraft({ template = types.NPC.record(player),
                name = 'NPCWEAP ' .. i, isEssential = false, isPersistent = false, isRespawning = false }))
            local actor = world.createObject(record.id)
            world.createObject(weapon, 1):moveInto(types.Actor.inventory(actor))
            actor:teleport(cell, player.position + util.vector3(side * 60, 420, 0),
                { onGround = true, rotation = util.transform.rotateZ(-side * math.pi / 2) })
            actor:addScript('duelist.lua')
            pair[i] = actor
        end
        wait(0.3)
        for _, a in ipairs(pair) do a:sendEvent('duelDuelistConfigure', { weapon = weapon, health = 60 }) end
        local function engage()
            ragdoll.setCombatTarget(pair[1], pair[2])
            ragdoll.setCombatTarget(pair[2], pair[1])
        end
        engage()
        wait(0.5)
        for _, a in ipairs(pair) do ragdoll.setPowered(a, true) end
        local start, falls, was, refresh = core.getSimulationTime(), 0, {}, 0
        local function hp(a) return types.Actor.stats.dynamic.health(a).current end
        while core.getSimulationTime() - start < 60 and hp(pair[1]) > 0 and hp(pair[2]) > 0 do
            if core.getSimulationTime() - refresh > 2 then refresh = core.getSimulationTime() engage() end
            for i, a in ipairs(pair) do
                local s = ragdoll.getState(a)
                local m = s and s.controller and s.controller.mode
                if m == 'fallen' and was[i] ~= 'fallen' then falls = falls + 1 end
                was[i] = m
            end
            coroutine.yield()
        end
        local lost = 120 - math.max(hp(pair[1]), 0) - math.max(hp(pair[2]), 0)
        print(string.format('NPCWEAP-01 %s seconds=%.0f health_lost=%.0f falls=%d death=%s', weapon,
            core.getSimulationTime() - start, lost, falls, tostring(hp(pair[1]) <= 0 or hp(pair[2]) <= 0)))
        wait(1)
        for _, a in ipairs(pair) do a:remove() end
        wait(0.3)
        testing.expect(lost > 0, 'nobody was hurt')
    end)
end
-- THREAT-01 and CHAOS-01..04: live fights against a ranked duelist foe on the flat test floor.
local ranks = {
    weak = { level = 3, longblade = 25, block = 25, strength = 40, agility = 35, endurance = 40, speed = 40,
        willpower = 35, luck = 40, acrobatics = 20 },
    middle = { level = 15, longblade = 55, block = 45, strength = 60, agility = 55, endurance = 55, speed = 55,
        willpower = 50, luck = 50, acrobatics = 35 },
    strong = { level = 35, longblade = 90, block = 75, strength = 85, agility = 85, endurance = 80, speed = 75,
        willpower = 80, luck = 65, acrobatics = 50 },
    master = { level = 50, longblade = 95, block = 90, strength = 95, agility = 95, endurance = 90, speed = 85,
        willpower = 90, luck = 80, acrobatics = 65 },
}
local function wrapAngle(a) return (a + math.pi) % (2 * math.pi) - math.pi end
local function clamp(x, lo, hi) return math.max(lo, math.min(hi, x)) end
local function runFight(opts)
    local types = require('openmw.types')
    local player = world.players[1]
    local cell, floor = 'OpenMW Ragdoll Test Floor', util.vector3(600, -900, 0)
    local rank = opts.rank or 'middle'
    local lock = opts.lock ~= false
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    player:teleport(cell, floor, { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(1)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(true)
    local playerWeapon = opts.playerWeapon or 'iron longsword'
    if not types.Actor.inventory(player):find(playerWeapon) then
        world.createObject(playerWeapon, 1):moveInto(types.Actor.inventory(player))
    end
    wait(0.2)
    player:sendEvent('threatArm', { weapon = playerWeapon, skills = opts.playerSkills })
    player:sendEvent('awningHealth', { value = 10000 })
    if opts.thirdPerson then player:sendEvent('awningCamera', { thirdPerson = true, distance = 260, pitch = 0.22 }) end
    if opts.refillFatigue then player:sendEvent('awningFatigue', {}) end
    local sprintUsed = opts.sprint ~= nil
    if opts.sprint then player:sendEvent('awningSprint', opts.sprint) end
    local record = world.createRecord(types.NPC.createRecordDraft({ template = types.NPC.record(player),
        name = opts.label .. ' ' .. rank, isEssential = false, isPersistent = false, isRespawning = false }))
    local foe = world.createObject(record.id)
    local foeWeapon = opts.foeWeapon or 'iron longsword'
    if not opts.foeUnarmed then
        world.createObject(foeWeapon, 1):moveInto(types.Actor.inventory(foe))
    end
    if opts.foeShield then
        world.createObject(opts.foeShield, 1):moveInto(types.Actor.inventory(foe))
    end
    foe:teleport(cell, player.position + util.vector3(0, opts.gap or 220, 0),
        { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    foe:addScript('duelist.lua')
    wait(0.3)
    local config = { weapon = foeWeapon, shield = opts.foeShield, unarmed = opts.foeUnarmed, health = 5000, fight = 90 }
    for key, value in pairs(ranks[rank]) do config[key] = value end
    if opts.foeSkills then
        for key, value in pairs(opts.foeSkills) do config[key] = value end
    end
    foe:sendEvent('duelDuelistConfigure', config)
    wait(1)
    ragdoll.setPowered(player, true)
    ragdoll.setPowered(foe, true)
    wait(1)
    ragdoll.setCombatTarget(foe, player)
    if lock then ragdoll.pressTargetLock()
    elseif ragdoll.targetLockState().locked then ragdoll.pressTargetLock() end
    ragdoll.prepareMouseInput()
    local hp = function(a) return types.Actor.stats.dynamic.health(a).current end
    local mine, its = hp(player), hp(foe)
    local near = { 0, 0, 0 }
    local start, refresh, falls, was, held = core.getSimulationTime(), 0, 0, nil, false
    local lastHp, lastHitT, curRun, maxRun = mine, nil, 0, 0
    local lastContacts, lastContactT, curContactRun, maxContactRun = 0, nil, 0, 0
    local downSince, upAt, hitsInGrace = nil, nil, 0
    local lastGraceHp = mine
    local ctx = {
        player = player,
        foe = foe,
        cutDown = function()
            if not held then
                ragdoll.injectMouseInput(0, 0, true, 1)
                held = true
            end
        end,
        cutUp = function()
            if held then
                ragdoll.injectMouseInput(0, 0, false, 1)
                held = false
            end
        end,
        isHeld = function() return held end,
        setSprint = function(v)
            sprintUsed = true
            player:sendEvent('awningSprint', v or false)
        end,
    }
    while core.getSimulationTime() - start < (opts.duration or 25) do
        local t = core.getSimulationTime() - start
        if t - refresh > 2 then
            refresh = t
            ragdoll.setCombatTarget(foe, player)
            if lock and not ragdoll.targetLockState().locked then ragdoll.pressTargetLock() end
            if opts.refillFatigue then player:sendEvent('awningFatigue', {}) end
        end
        local diff = foe.position - player.position
        ctx.t = t
        ctx.dist = math.sqrt(diff.x ^ 2 + diff.y ^ 2)
        ctx.bearing = math.atan2(diff.x, diff.y)
        ctx.yaw = player.rotation:getYaw()
        ctx.yawErr = wrapAngle(ctx.bearing - ctx.yaw)
        opts.onTick(ctx)
        local s = ragdoll.getState(player)
        local m = s and s.controller and s.controller.mode
        local isDown = (m == 'falling' or m == 'fallen' or m == 'getting_up' or m == 'blend_back')
        if m == 'fallen' and was ~= 'fallen' then falls = falls + 1 end
        if isDown then
            if not downSince then downSince = t end
            upAt = nil
        elseif downSince then
            upAt = t
            downSince = nil
        end
        was = m
        local inGrace = (isDown and m ~= 'falling') or (upAt and (t - upAt) < 0.90)
        local curHp = hp(player)
        if curHp < lastHp - 0.01 then
            if inGrace then hitsInGrace = hitsInGrace + 1 end
            if lastHitT and (t - lastHitT) <= 0.7 then
                curRun = curRun + 1
            else
                curRun = 1
            end
            if curRun > maxRun then maxRun = curRun end
            lastHitT = t
            lastHp = curHp
        end
        local fs = ragdoll.getState(foe)
        local fr = fs and fs.strikeResults or {}
        local contacts = (fr.touched or 0) + (fr.guarded or 0)
        if contacts > lastContacts then
            local added = contacts - lastContacts
            if lastContactT and (t - lastContactT) <= 0.7 then
                curContactRun = curContactRun + added
            else
                curContactRun = added
            end
            if curContactRun > maxContactRun then maxContactRun = curContactRun end
            lastContactT = t
            lastContacts = contacts
        end
        near[1], near[2], near[3] = near[1] + 1, near[2] + (ctx.dist < 50 and 1 or 0), near[3] + (ctx.dist < 70 and 1 or 0)
        coroutine.yield()
    end
    ctx.cutUp()
    player:sendEvent('touchWalk', { value = 0, side = 0, yawRate = false })
    if sprintUsed then player:sendEvent('awningSprint', false) end
    local s = ragdoll.getState(foe)
    local r = s and s.strikeResults or {}
    local pState = ragdoll.getState(player)
    local pr = pState and pState.strikeResults or {}
    print(string.format('%s %s attacks=%d touched=%d guarded=%d interrupted=%d short=%d not_made=%d '
        .. 'player_lost=%.0f foe_lost=%.0f player_falls=%d grace_hits=%d max_run=%d max_run_contact=%d under_50=%.0f%% under_70=%.0f%%',
        opts.label, rank, r.attacks or 0, r.touched or 0, r.guarded or 0, r.interrupted or 0, r.short or 0,
        r.notMade or 0, mine - hp(player), its - hp(foe), falls, hitsInGrace, maxRun, maxContactRun,
        100 * near[2] / near[1], 100 * near[3] / near[1]))
    if opts.minAttacks then
        testing.expect((r.attacks or 0) >= opts.minAttacks,
            string.format('%s made only %d attacks (expected >= %d)', opts.label, r.attacks or 0, opts.minAttacks))
    end
    if ragdoll.targetLockState().locked then ragdoll.pressTargetLock() end
    ragdoll.setPowered(foe, false)
    foe:remove()
    ragdoll.setPlayerAlwaysHits(false)
    wait(0.3)
end
-- THREAT-01: 30 s against a player who fights as people do: locked on, circling, backing off, a cut every 1.6 s.
for _, rank in ipairs({ 'weak', 'middle', 'strong', 'master' }) do
    testing.registerGlobalTest('THREAT-01 ' .. rank .. ' enemy against a moving player', function()
        local step, cutAt = -1, 1.0
        local plan = { { 0, 1 }, { 0, 1 }, { -1, 0 }, { 0, -1 }, { 0, -1 }, { 1, 0 }, { 0, 0 } }
        runFight({
            label = 'THREAT-01', rank = rank, duration = 30, lock = true,
            onTick = function(ctx)
                if math.floor(ctx.t / 0.7) ~= step then
                    step = math.floor(ctx.t / 0.7)
                    local move = plan[step % #plan + 1]
                    ctx.player:sendEvent('touchWalk', { value = move[1], side = move[2] })
                end
                if not ctx.isHeld() and ctx.t >= cutAt then
                    ctx.cutDown()
                elseif ctx.isHeld() and ctx.t >= cutAt + 0.12 then
                    ctx.cutUp()
                    cutAt = cutAt + 1.6
                end
            end,
        })
    end)
end
-- THREAT-W35: 30 s fight each for a level 35 (strong) enemy across five loadouts:
-- claymore, sword and shield, spear, dagger, bare hands.
for _, spec in ipairs({
    { tag = 'claymore', weapon = 'iron claymore', skills = { longblade = 90 } },
    { tag = 'sword and shield', weapon = 'iron longsword', shield = 'iron_shield', skills = { longblade = 90, block = 85 } },
    { tag = 'spear', weapon = 'iron spear', skills = { spear = 90 } },
    { tag = 'dagger', weapon = 'iron dagger', skills = { shortblade = 90 } },
    { tag = 'bare hands', unarmed = true, skills = { handtohand = 90 } },
}) do
    testing.registerGlobalTest('THREAT-W35 strong ' .. spec.tag, function()
        local step, cutAt = -1, 1.0
        local plan = { { 0, 1 }, { 0, 1 }, { -1, 0 }, { 0, -1 }, { 0, -1 }, { 1, 0 }, { 0, 0 } }
        runFight({
            label = 'THREAT-W35-' .. spec.tag:gsub(' ', '-'),
            rank = 'strong',
            duration = 30,
            lock = true,
            foeWeapon = spec.weapon,
            foeShield = spec.shield,
            foeUnarmed = spec.unarmed,
            foeSkills = spec.skills,
            minAttacks = 4,
            onTick = function(ctx)
                if math.floor(ctx.t / 0.7) ~= step then
                    step = math.floor(ctx.t / 0.7)
                    local move = plan[step % #plan + 1]
                    ctx.player:sendEvent('touchWalk', { value = move[1], side = move[2] })
                end
                if not ctx.isHeld() and ctx.t >= cutAt then
                    ctx.cutDown()
                elseif ctx.isHeld() and ctx.t >= cutAt + 0.12 then
                    ctx.cutUp()
                    cutAt = cutAt + 1.6
                end
            end,
        })
    end)
end

-- GETUP-L35-01: knock down the player right beside a level 35 enemy with a
-- longsword, let the player rise normally, and report blows taken from fall
-- until 1 s after standing, whether the player got up, and whether a second
-- fall followed within 2 s of standing.
testing.registerGlobalTest('GETUP-L35-01 knockdown beside level 35 longsword', function()
    local knocked, restored = false, false
    local fallAt, standAt, refallAt = nil, nil, nil
    local wasDown, gotUp, refallWithin2s = false, false, false
    local blowsHp, blowsTouched = 0, 0
    local prevHp, prevTouched = nil, nil
    runFight({
        label = 'GETUP-L35-01', rank = 'strong', foeWeapon = 'iron longsword', duration = 14, lock = true, gap = 90,
        onTick = function(ctx)
            local types = require('openmw.types')
            local hpNow = types.Actor.stats.dynamic.health(ctx.player).current
            local ps = ragdoll.getState(ctx.player)
            local mode = ps and ps.controller and ps.controller.mode
            local fs = ragdoll.getState(ctx.foe)
            local touchedNow = (fs and fs.strikeResults and fs.strikeResults.touched) or 0
            if not knocked and ctx.t >= 1.0 then
                knocked = true
                prevHp = hpNow
                prevTouched = touchedNow
                ctx.player:sendEvent('awningFatigue', { value = -50 })
            end
            if knocked and not restored and ctx.t >= 1.7 then
                restored = true
                ctx.player:sendEvent('awningFatigue', { value = 300 })
            end
            if knocked and prevHp then
                local isDown = (mode == 'falling' or mode == 'fallen' or mode == 'getting_up' or mode == 'blend_back')
                if not wasDown and (mode == 'falling' or mode == 'fallen') then
                    wasDown = true
                    fallAt = ctx.t
                elseif wasDown and not gotUp and not isDown then
                    gotUp = true
                    standAt = ctx.t
                elseif gotUp and not refallWithin2s and (mode == 'falling' or mode == 'fallen')
                    and standAt and (ctx.t - standAt) <= 2.0 then
                    refallWithin2s = true
                    refallAt = ctx.t - standAt
                end
                local inWindow = wasDown and (not standAt or (ctx.t - standAt) <= 1.0)
                if hpNow < prevHp - 0.01 then
                    if inWindow then blowsHp = blowsHp + 1 end
                    prevHp = hpNow
                end
                if touchedNow > prevTouched then
                    if inWindow then blowsTouched = blowsTouched + (touchedNow - prevTouched) end
                    prevTouched = touchedNow
                end
            end
        end,
    })
    local riseSec = (fallAt and standAt) and (standAt - fallAt) or -1
    print(string.format('GETUP-L35-01 summary was_down=%s got_up=%s rise_s=%.2f blows_hp=%d blows_touched=%d refall_2s=%s refall_dt=%s',
        tostring(wasDown), tostring(gotUp), riseSec, blowsHp, blowsTouched, tostring(refallWithin2s),
        refallAt and string.format('%.2f', refallAt) or '-'))
    testing.expect(wasDown, 'player was never knocked down')
end)

-- HAFT-FIGHT-01: player and enemy both use iron spear, then wooden staff:
-- tests thrusts, swings (landing and paying damage), guard holding, and 0 falls from swings.
for _, spec in ipairs({
    { tag = 'iron spear', skill = 'spear' },
    { tag = 'wooden staff', skill = 'bluntweapon' },
}) do
    testing.registerGlobalTest('HAFT-FIGHT-01 player and enemy ' .. spec.tag, function()
        local phase, phaseAt, cycle = 'guard', 0, 0
        local dragSent = 0
        runFight({
            label = 'HAFT-FIGHT-' .. spec.tag:gsub(' ', '-'),
            rank = 'middle',
            duration = 28,
            lock = true,
            gap = 150,
            playerWeapon = spec.tag,
            playerSkills = { [spec.skill] = 85, block = 80 },
            foeWeapon = spec.tag,
            foeSkills = { [spec.skill] = 75, block = 65 },
            minAttacks = 4,
            onTick = function(ctx)
                local dt = ctx.t - phaseAt
                if phase == 'guard' then
                    ctx.player:sendEvent('touchWalk', { value = ctx.dist > 140 and 1 or 0, side = 0 })
                    ragdoll.setGuard(ctx.player, true)
                    if dt >= 2.2 then
                        ragdoll.setGuard(ctx.player, false)
                        cycle = cycle + 1
                        phase, phaseAt, dragSent = 'attack', ctx.t, 0
                        ctx.cutDown()
                    end
                elseif phase == 'attack' then
                    ctx.player:sendEvent('touchWalk', { value = ctx.dist > 105 and 1 or 0, side = 0 })
                    -- Alternate thrusts (drag down -> push up) and swings (drag right -> slash left, chop down)
                    local mode = cycle % 3
                    local dx, dy = 0, 0
                    if mode == 1 then -- thrust
                        dx, dy = 0, dt < 0.25 and 1400 or -2200
                    elseif mode == 2 then -- forehand slash
                        dx, dy = dt < 0.25 and 1600 or -2600, 0
                    else -- overhead chop
                        dx, dy = 0, dt < 0.25 and -1600 or 2600
                    end
                    local stepX, stepY = math.floor(dx / 15), math.floor(dy / 15)
                    ragdoll.injectMouseInput(stepX, stepY)
                    if dt >= 0.55 then
                        ctx.cutUp()
                        phase, phaseAt = 'recover', ctx.t
                    end
                else
                    ctx.player:sendEvent('touchWalk', { value = ctx.dist < 110 and -1 or 0, side = 1 })
                    if dt >= 0.9 then
                        phase, phaseAt = 'guard', ctx.t
                    end
                end
            end,
        })
        ragdoll.setGuard(world.players[1], false)
    end)
end

-- CHAOS-01: runs and sprints rings and figure-eights around the foe, hard direction switches every 0.55-0.9 s, occasional cuts.
testing.registerGlobalTest('CHAOS-01 running around', function()
    local moves = {
        { dur = 0.70, offset =  1.50, fwd =  1, side =  0 }, -- ring CW
        { dur = 0.60, offset = -1.50, fwd =  1, side =  0 }, -- hard figure-eight flip CCW
        { dur = 0.80, offset = -0.60, fwd =  1, side = -1 }, -- diagonal cut left
        { dur = 0.55, offset =  0.40, fwd = -1, side =  1 }, -- sudden back-right juke
        { dur = 0.85, offset = -1.50, fwd =  1, side =  0 }, -- ring CCW
        { dur = 0.60, offset =  1.50, fwd =  1, side =  0 }, -- hard figure-eight flip CW
        { dur = 0.75, offset =  0.55, fwd =  1, side =  1 }, -- diagonal cut right
        { dur = 0.55, offset = -0.35, fwd = -1, side = -1 }, -- sudden back-left juke
    }
    local idx, nextSwitch, nextSprint, sprinting = 1, 0.70, 2.5, false
    local nextCut, cutStart, cutEnd = 2.2, nil, nil
    runFight({
        label = 'CHAOS-01', rank = 'middle', duration = 25, lock = false, refillFatigue = true, thirdPerson = true,
        onTick = function(ctx)
            if ctx.t >= nextSprint then
                sprinting = not sprinting
                ctx.setSprint(sprinting and 95 or false)
                nextSprint = ctx.t + 2.6
            end
            if ctx.t >= nextSwitch then
                idx = idx % #moves + 1
                nextSwitch = ctx.t + moves[idx].dur
            end
            if not cutStart and ctx.t >= nextCut and ctx.dist < 185 then
                cutStart, cutEnd = ctx.t, ctx.t + 0.24
            end
            local m = moves[idx]
            local wantedYaw, fwd, side
            if cutStart then
                wantedYaw = ctx.bearing
                fwd = ctx.dist > 110 and 1 or 0
                side = 0
                if not ctx.isHeld() and ctx.t >= cutStart + 0.08 and ctx.t < cutStart + 0.20 then
                    ctx.cutDown()
                elseif ctx.isHeld() and ctx.t >= cutStart + 0.20 then
                    ctx.cutUp()
                end
                if ctx.t >= cutEnd then
                    ctx.cutUp()
                    cutStart, cutEnd, nextCut = nil, nil, ctx.t + 2.2
                end
            else
                local offset = m.offset
                if ctx.dist > 220 then
                    offset, fwd, side = 0, 1, 0
                elseif ctx.dist > 165 then
                    offset, fwd, side = offset * 0.55, 1, m.side
                elseif ctx.dist < 75 then
                    offset = (offset >= 0 and 1 or -1) * 1.95
                    fwd, side = m.fwd, m.side
                else
                    fwd, side = m.fwd, m.side
                end
                wantedYaw = wrapAngle(ctx.bearing + offset)
            end
            local yawRate = clamp(wrapAngle(wantedYaw - ctx.yaw) * 9, -9.5, 9.5)
            ctx.player:sendEvent('touchWalk', { value = fwd, side = side, run = true, yawRate = yawRate })
        end,
    })
end)
-- CHAOS-02: runs straight into the foe again and again (body contact + shove), then keeps pressing forward against them.
testing.registerGlobalTest('CHAOS-02 pushing into them', function()
    local phase, phaseAt, cycle, shoved, pressedShove = 'charge', 0, 1, false, false
    runFight({
        label = 'CHAOS-02', rank = 'middle', duration = 25, lock = true, refillFatigue = true, thirdPerson = true,
        onTick = function(ctx)
            local useShove = (cycle % 2 == 1)
            local dtPhase = ctx.t - phaseAt
            if phase == 'back' then
                ctx.player:sendEvent('touchWalk', { value = -1, side = 0, run = true })
                if ctx.dist >= 170 or dtPhase >= 0.85 then
                    cycle = cycle + 1
                    ctx.setSprint((cycle % 2 == 0) and 90 or false)
                    phase, phaseAt, shoved, pressedShove = 'charge', ctx.t, false, false
                end
            elseif phase == 'charge' then
                ctx.player:sendEvent('touchWalk', { value = 1, side = 0, run = true })
                if useShove and not shoved and ctx.dist <= 82 then
                    ragdoll.shove(ctx.player)
                    shoved = true
                end
                if ctx.dist <= 65 or dtPhase >= 1.6 then
                    phase, phaseAt = 'press', ctx.t
                end
            else -- press: keep driving straight into the foe's body
                ctx.player:sendEvent('touchWalk', { value = 1, side = 0, run = true })
                if useShove and not pressedShove and dtPhase >= 1.0 and ctx.dist <= 85 then
                    ragdoll.shove(ctx.player)
                    pressedShove = true
                end
                if dtPhase >= 2.0 then
                    phase, phaseAt = 'back', ctx.t
                end
            end
        end,
    })
end)
-- CHAOS-03: cut, then at once turn the view 90-180 degrees and move away; turn back; repeat. No target lock.
testing.registerGlobalTest('CHAOS-03 hit then turn', function()
    local turns = { 120, -155, 175, -100, 145, -170, 110, -135, 165, -115 }
    local awayDurs = { 0.90, 1.05, 0.85, 1.10, 0.95 }
    local phase, phaseAt, cycle, awayYaw = 'close', 0, 0, 0
    runFight({
        label = 'CHAOS-03', rank = 'middle', duration = 25, lock = false, sprint = 75, refillFatigue = true, thirdPerson = true,
        onTick = function(ctx)
            local dtPhase = ctx.t - phaseAt
            if phase == 'close' then
                local yawRate = clamp(ctx.yawErr * 9, -9.5, 9.5)
                local fwd = ctx.dist > 95 and 1 or 0
                ctx.player:sendEvent('touchWalk', { value = fwd, side = 0, run = true, yawRate = yawRate })
                if (ctx.dist <= 115 and math.abs(ctx.yawErr) < 0.28) or (dtPhase >= 2.2 and ctx.dist <= 155) then
                    phase, phaseAt = 'cut', ctx.t
                    ctx.player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = 0 })
                    ctx.cutDown()
                end
            elseif phase == 'cut' then
                ctx.player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = 0 })
                if dtPhase >= 0.12 then
                    ctx.cutUp()
                    cycle = cycle + 1
                    local deg = turns[(cycle - 1) % #turns + 1]
                    awayYaw = wrapAngle(ctx.yaw + math.rad(deg))
                    phase, phaseAt = 'away', ctx.t
                end
            elseif phase == 'away' then
                local yawRate = clamp(wrapAngle(awayYaw - ctx.yaw) * 9, -9.5, 9.5)
                ctx.player:sendEvent('touchWalk', { value = 1, side = 0, run = true, yawRate = yawRate })
                if dtPhase >= awayDurs[(cycle - 1) % #awayDurs + 1] then
                    phase, phaseAt = 'turn_back', ctx.t
                end
            else -- turn_back
                local yawRate = clamp(ctx.yawErr * 9, -9.5, 9.5)
                local fwd = math.abs(ctx.yawErr) < 1.1 and 1 or 0
                ctx.player:sendEvent('touchWalk', { value = fwd, side = 0, run = true, yawRate = yawRate })
                if math.abs(ctx.yawErr) < 0.25 or dtPhase >= 0.85 then
                    phase, phaseAt = 'close', ctx.t
                end
            end
        end,
    })
end)
-- CHAOS-04: sprint in, one cut, straight back out past weapon reach, pause, in again; varied rhythm.
testing.registerGlobalTest('CHAOS-04 in and out', function()
    local beats = {
        { outDist = 230, pause = 0.25, sprint = 95 },
        { outDist = 310, pause = 0.95, sprint = 100 },
        { outDist = 200, pause = 0.15, sprint = 90 },
        { outDist = 280, pause = 0.65, sprint = 95 },
        { outDist = 250, pause = 1.20, sprint = 100 },
        { outDist = 215, pause = 0.35, sprint = 90 },
    }
    local idx, phase, phaseAt = 1, 'in', 0
    runFight({
        label = 'CHAOS-04', rank = 'middle', duration = 25, lock = true, sprint = beats[1].sprint, refillFatigue = true, thirdPerson = true,
        onTick = function(ctx)
            local beat = beats[idx]
            local dtPhase = ctx.t - phaseAt
            if phase == 'in' then
                ctx.player:sendEvent('touchWalk', { value = 1, side = 0, run = true })
                if ctx.dist <= 105 or dtPhase >= 1.6 then
                    phase, phaseAt = 'cut', ctx.t
                    ctx.player:sendEvent('touchWalk', { value = 0, side = 0, run = false })
                    ctx.cutDown()
                end
            elseif phase == 'cut' then
                ctx.player:sendEvent('touchWalk', { value = 0, side = 0, run = false })
                if dtPhase >= 0.12 then
                    ctx.cutUp()
                    phase, phaseAt = 'out', ctx.t
                end
            elseif phase == 'out' then
                ctx.player:sendEvent('touchWalk', { value = -1, side = 0, run = true })
                if ctx.dist >= beat.outDist or dtPhase >= 1.35 then
                    phase, phaseAt = 'pause', ctx.t
                end
            else -- pause
                ctx.player:sendEvent('touchWalk', { value = 0, side = 0, run = false })
                if dtPhase >= beat.pause then
                    idx = idx % #beats + 1
                    ctx.setSprint(beats[idx].sprint)
                    phase, phaseAt = 'in', ctx.t
                end
            end
        end,
    })
end)
-- GETUP-REACT-01: enemy knocked down beside the player, player attacks as they rise.
-- Measures falls, get-up completion, hits taken from fall to 2 s after standing,
-- refalls within 2 s of standing, and weapon retention (paired with RAGDOLL_GETUP_REACT logs).
local function runGetUpReactCase(opts)
    local types = require('openmw.types')
    local player = world.players[1]
    local cell = opts.cell or 'OpenMW Ragdoll Test Floor'
    local playerPos = opts.playerPos or util.vector3(600, -900, 0)
    local playerYaw = opts.playerYaw or 0
    local foeOffset = opts.foeOffset or util.vector3(0, 95, 0)
    local foeYaw = opts.foeYaw or math.pi
    local rank = opts.rank or 'strong'
    local numFalls = opts.falls or 5
    local attackWhileRising = opts.attack ~= false
    local restoreRatio = opts.restoreRatio or 0.85

    require('openmw.interfaces').RagdollDev.autoDuel(false)
    player:teleport(cell, playerPos, { onGround = true, rotation = util.transform.rotateZ(playerYaw) })
    wait(1.0)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(true)
    local playerWeapon = 'iron longsword'
    if not types.Actor.inventory(player):find(playerWeapon) then
        world.createObject(playerWeapon, 1):moveInto(types.Actor.inventory(player))
    end
    wait(0.2)
    player:sendEvent('threatArm', { weapon = playerWeapon, skills = { longblade = 70 } })
    player:sendEvent('awningHealth', { value = 10000 })
    player:sendEvent('awningFatigue', {})
    if opts.thirdPerson then
        player:sendEvent('awningCamera', { thirdPerson = true, distance = opts.camDist or 240, pitch = opts.camPitch or 0.24 })
    end

    local record = world.createRecord(types.NPC.createRecordDraft({
        template = types.NPC.record(player),
        name = opts.label .. ' ' .. rank,
        isEssential = false, isPersistent = false, isRespawning = false,
    }))
    local foe = world.createObject(record.id)
    world.createObject('iron longsword', 1):moveInto(types.Actor.inventory(foe))
    if opts.foeArmor then
        for _, itemId in ipairs(opts.foeArmor) do
            world.createObject(itemId, 1):moveInto(types.Actor.inventory(foe))
        end
    end
    foe:teleport(cell, player.position + foeOffset, { onGround = true, rotation = util.transform.rotateZ(foeYaw) })
    foe:addScript('duelist.lua')
    wait(0.3)
    local config = { weapon = 'iron longsword', health = 5000, fight = 90 }
    for key, value in pairs(ranks[rank]) do config[key] = value end
    if opts.foeSkills then
        for key, value in pairs(opts.foeSkills) do config[key] = value end
    end
    foe:sendEvent('duelDuelistConfigure', config)
    wait(1.0)
    ragdoll.setPowered(player, true)
    ragdoll.setPowered(foe, true)
    wait(1.0)
    ragdoll.setCombatTarget(foe, player)
    if ragdoll.targetLockState().locked then ragdoll.pressTargetLock() end
    ragdoll.prepareMouseInput()

    local deckZ = player.position.z
    local minZ = foe.position.z
    local hp = function(a) return types.Actor.stats.dynamic.health(a).current end
    local held = false
    local function cutDown()
        if not held then
            ragdoll.injectMouseInput(0, 0, true, 1)
            held = true
        end
    end
    local function cutUp()
        if held then
            ragdoll.injectMouseInput(0, 0, false, 1)
            held = false
        end
    end
    local function foeMode()
        local s = ragdoll.getState(foe)
        return s and s.controller and s.controller.mode or 'none'
    end
    local function foeWeaponHeld()
        local eq = types.Actor.getEquipment(foe)
        return eq and eq[types.Actor.EQUIPMENT_SLOT.CarriedRight] ~= nil
    end
    local function steerPlayerToFoe(targetDist)
        local diff = foe.position - player.position
        local dist = math.sqrt(diff.x ^ 2 + diff.y ^ 2)
        local bearing = math.atan2(diff.x, diff.y)
        local yawErr = wrapAngle(bearing - player.rotation:getYaw())
        local yawRate = clamp(yawErr * 10, -10, 10)
        local wantFwd = 0
        if not opts.stayStill and math.abs(yawErr) < 0.6 then
            if dist > targetDist + 10 then wantFwd = 1
            elseif dist < targetDist - 22 then wantFwd = -0.5 end
        end
        player:sendEvent('touchWalk', { value = wantFwd, side = 0, run = dist > 150, yawRate = yawRate })
        return dist, yawErr
    end

    local completedFalls, gotUps, totalHitsHp, totalHitsTouched, totalRefalls2s, weaponDropped = 0, 0, 0, 0, 0, 0
    for f = 1, numFalls do
        if opts.repositionEachFall then
            local fOff = opts.repositionEachFall(f)
            cutUp()
            player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
            player:teleport(cell, playerPos, { onGround = true, rotation = util.transform.rotateZ(playerYaw) })
            foe:teleport(cell, playerPos + fOff, { onGround = true, rotation = util.transform.rotateZ(foeYaw) })
            wait(0.8)
        elseif not opts.stayStill then
            local closeStart = core.getSimulationTime()
            while core.getSimulationTime() - closeStart < 2.5 do
                local d = steerPlayerToFoe(82)
                if d <= 98 then break end
                coroutine.yield()
            end
        end
        ragdoll.setCombatTarget(foe, player)
        player:sendEvent('awningFatigue', {})
        local t0 = core.getSimulationTime()
        local fell = false
        while core.getSimulationTime() - t0 < 4.5 do
            foe:sendEvent('duelistFatigue', { value = -60 })
            steerPlayerToFoe(82)
            local m = foeMode()
            minZ = math.min(minZ, foe.position.z)
            if m == 'falling' or m == 'fallen' then
                fell = true
                break
            end
            coroutine.yield()
        end
        if fell then
            completedFalls = completedFalls + 1
            local fallStart = core.getSimulationTime()
            local prevHp = hp(foe)
            local ps0 = ragdoll.getState(player)
            local prevTouched = (ps0 and ps0.strikeResults and ps0.strikeResults.touched) or 0
            local restored, gotUp, refall2s = false, false, false
            local standAt, gettingUpAt, nextCutAt, cutEndAt = nil, nil, nil, nil
            local hitsHp, hitsTouched, cutsSent = 0, 0, 0
            local droppedThisFall = false
            local prevDown = true

            while true do
                local now = core.getSimulationTime()
                local dtFall = now - fallStart
                local m = foeMode()
                minZ = math.min(minZ, foe.position.z)
                if not foeWeaponHeld() then droppedThisFall = true end

                if not restored and ((m == 'fallen' and dtFall >= 0.45) or dtFall >= 1.1) then
                    restored = true
                    foe:sendEvent('duelistFatigue', { ratio = restoreRatio })
                end
                if opts.filmFoe then
                    local away = foe.position - player.position
                    away = util.vector3(away.x, away.y, 0):normalize()
                    local beside = util.vector3(away.y, -away.x, 0)
                    player:sendEvent('filmCamera', { from = foe.position + away * 150 + beside * 90
                        + util.vector3(0, 0, 70), at = foe.position + util.vector3(0, 0, 45) })
                end
                local isDown = (m == 'falling' or m == 'fallen' or m == 'getting_up' or m == 'blend_back')
                if (m == 'getting_up' or m == 'blend_back') and not gettingUpAt then
                    gettingUpAt = now
                end
                if restored and prevDown and not isDown and not gotUp then
                    gotUp = true
                    standAt = now
                end
                prevDown = isDown
                if gotUp and standAt and not refall2s and (now - standAt) >= 0.10 and (now - standAt) <= 2.0
                    and (m == 'falling' or m == 'fallen') then
                    refall2s = true
                end

                local dist, yawErr = steerPlayerToFoe(80)

                local inAttackWindow = attackWhileRising and restored
                    and ((gettingUpAt and (now - gettingUpAt) >= 0.35) or m == 'blend_back'
                        or (standAt and (now - standAt) <= 1.5))
                if inAttackWindow and dist <= 130 and math.abs(yawErr) < 0.55 then
                    if not held and (not nextCutAt or now >= nextCutAt) then
                        cutDown()
                        cutsSent = cutsSent + 1
                        cutEndAt = now + 0.18
                    end
                end
                if held and cutEndAt and now >= cutEndAt then
                    cutUp()
                    nextCutAt = now + (opts.cutPeriod or 0.55)
                    cutEndAt = nil
                end

                local inMeasure = not standAt or (now - standAt) <= 2.0
                local curHp = hp(foe)
                if curHp < prevHp - 0.01 then
                    if inMeasure then hitsHp = hitsHp + 1 end
                    prevHp = curHp
                end
                local ps = ragdoll.getState(player)
                local touchedNow = (ps and ps.strikeResults and ps.strikeResults.touched) or 0
                if touchedNow > prevTouched then
                    if inMeasure then hitsTouched = hitsTouched + (touchedNow - prevTouched) end
                    prevTouched = touchedNow
                end

                if (standAt and (now - standAt) >= (opts.postStandWait or 2.4)) or dtFall >= 9.0 then
                    break
                end
                coroutine.yield()
            end
            cutUp()
            player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
            if gotUp then gotUps = gotUps + 1 end
            totalHitsHp = totalHitsHp + hitsHp
            totalHitsTouched = totalHitsTouched + hitsTouched
            if refall2s then totalRefalls2s = totalRefalls2s + 1 end
            if droppedThisFall then weaponDropped = weaponDropped + 1 end
            local riseSec = standAt and (standAt - fallStart) or -1
            print(string.format('%s rank=%s fall=%d got_up=%s rise_s=%.2f cuts=%d hits_hp=%d hits_touched=%d refall_2s=%s weapon_kept=%s min_z=%.1f',
                opts.label, rank, f, tostring(gotUp), riseSec, cutsSent, hitsHp, hitsTouched, tostring(refall2s),
                tostring(not droppedThisFall), minZ))
            if f < numFalls then
                wait(opts.betweenFalls or 1.6)
            end
        end
    end
    cutUp()
    player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
    print(string.format('%s_SUMMARY rank=%s falls=%d got_up=%d total_hits_hp=%d total_hits_touched=%d refalls_2s=%d weapon_dropped=%d deck_z=%.1f min_z=%.1f',
        opts.label, rank, completedFalls, gotUps, totalHitsHp, totalHitsTouched, totalRefalls2s, weaponDropped, deckZ, minZ))
    if ragdoll.targetLockState().locked then ragdoll.pressTargetLock() end
    ragdoll.setPowered(foe, false)
    foe:remove()
    ragdoll.setPlayerAlwaysHits(false)
    wait(0.3)
    testing.expect(completedFalls == numFalls, string.format('%s expected %d falls, got %d', opts.label, numFalls, completedFalls))
    testing.expect(weaponDropped == 0, string.format('%s enemy dropped weapon on %d falls', opts.label, weaponDropped))
    if opts.checkBridge then
        testing.expect(minZ > deckZ - 60, string.format('%s enemy rolled off bridge (min_z=%.1f vs deck_z=%.1f)', opts.label, minZ, deckZ))
    end
end

for _, rank in ipairs({ 'weak', 'middle', 'strong', 'master' }) do
    testing.registerGlobalTest('GETUP-REACT-01 ' .. rank .. ' attacked while rising', function()
        runGetUpReactCase({
            label = 'GETUP-REACT-01',
            rank = rank,
            falls = 5,
            attack = true,
            thirdPerson = false,
        })
    end)
end

testing.registerGlobalTest('GETUP-REACT-BRIDGE-01 narrow bridge no roll off', function()
    runGetUpReactCase({
        label = 'GETUP-REACT-BRIDGE-01',
        cell = '',
        playerPos = util.vector3(-19320, -14896, 400),
        playerYaw = -math.pi / 2,
        foeOffset = util.vector3(-90, 0, 0),
        foeYaw = math.pi / 2,
        rank = 'strong',
        foeSkills = { acrobatics = 85, agility = 90, speed = 85 },
        falls = 5,
        attack = true,
        checkBridge = true,
        repositionEachFall = function(f)
            if f <= 3 then return util.vector3(-90, 0, 0)
            else return util.vector3(-65, -24, 0) end
        end,
    })
end)

testing.registerGlobalTest('GETUP-REACT-BRIDGE-02 narrow bridge, low side roll', function()
    runGetUpReactCase({
        label = 'GETUP-REACT-BRIDGE-02',
        cell = '',
        playerPos = util.vector3(-19320, -14896, 400),
        playerYaw = -math.pi / 2,
        foeOffset = util.vector3(-90, 0, 0),
        foeYaw = math.pi / 2,
        rank = 'strong',
        foeSkills = { acrobatics = 65, agility = 65, speed = 85 },
        falls = 5,
        attack = true,
        checkBridge = true,
        repositionEachFall = function(f)
            if f <= 3 then return util.vector3(-90, 0, 0)
            else return util.vector3(-65, -24, 0) end
        end,
    })
end)

testing.registerGlobalTest('GETUP-REACT-CALM-01 not attacked while rising', function()
    runGetUpReactCase({
        label = 'GETUP-REACT-CALM-01',
        rank = 'strong',
        falls = 3,
        attack = false,
        stayStill = true,
        foeOffset = util.vector3(0, 110, 0),
    })
end)

testing.registerGlobalTest('GETUP-FILM-ROLL nimble enemy rolls away while rising', function()
    runGetUpReactCase({
        label = 'GETUP-FILM-ROLL',
        rank = 'master',
        foeSkills = { acrobatics = 95, agility = 95, speed = 90, strength = 45 },
        falls = 2,
        attack = true,
        thirdPerson = true,
        camDist = 230,
        camPitch = 0.24,
        restoreRatio = 1.0,
        postStandWait = 2.0,
    })
end)

testing.registerGlobalTest('GETUP-FILM-SIDEROLL ordinary enemy rolls low to the side while rising', function()
    runGetUpReactCase({
        label = 'GETUP-FILM-SIDEROLL',
        rank = 'master',
        foeSkills = { acrobatics = 65, agility = 65, speed = 90, strength = 45 },
        filmFoe = true,
        falls = 5,
        attack = true,
        thirdPerson = true,
        camDist = 230,
        camPitch = 0.24,
        restoreRatio = 1.0,
        postStandWait = 2.0,
    })
end)

-- The player's dodge key while getting up: an acrobat (Acrobatics and Agility
-- 70 and up) rolls out of it, anyone else gets up as before.
for name, case in pairs({ acrobat = { value = 90, rolls = true }, ordinary = { value = 45, rolls = false } }) do
    testing.registerGlobalTest('GETUP-PLAYER-ROLL ' .. name .. ' player dodges while rising', function()
        local types = require('openmw.types')
        local player = world.players[1]
        require('openmw.interfaces').RagdollDev.autoDuel(false)
        player:teleport('OpenMW Ragdoll Test Floor', util.vector3(600, -900, 0), { onGround = true })
        wait(1)
        ragdoll.setAutomaticRecovery(true)
        player:sendEvent('acrobatStats', { acrobatics = case.value, agility = case.value })
        player:sendEvent('awningHealth', { value = 10000 })
        player:sendEvent('awningFatigue', {})
        ragdoll.setPowered(player, true)
        player:sendEvent('awningCamera', { thirdPerson = true, distance = 260, pitch = 0.22 })
        wait(1.5)
        local function mode() return ragdoll.getState(player).controller.mode end
        for fall = 1, 2 do
            player:sendEvent('awningFatigue', { value = -60 })
            local start, risingAt, pressedAt, chestOver, refell = core.getSimulationTime(), nil, nil, 100, false
            local restored = false
            while core.getSimulationTime() - start < 9 do
                local now, m = core.getSimulationTime(), mode()
                if not restored and now - start > 1.2 then
                    restored = true
                    player:sendEvent('awningFatigue', {})
                end
                if restored and m == 'getting_up' and not risingAt then risingAt = now end
                if risingAt and not pressedAt and now - risingAt > 0.8 then
                    pressedAt = now
                    ragdoll.dodge(player)
                end
                if pressedAt then
                    local chest, pelvis
                    for _, part in ipairs(ragdoll.getState(player).bodies) do
                        if part.name == 'spine2' then chest = part.centerOfMass.z end
                        if part.name == 'pelvis' then pelvis = part.centerOfMass.z end
                    end
                    chestOver = math.min(chestOver, chest - pelvis) -- a roll reads about -27, a hunched rise -4
                    if now - pressedAt > 0.3 and (m == 'falling' or m == 'fallen') then refell = true end
                    if now - pressedAt > 3 then break end
                end
                coroutine.yield()
            end
            print(string.format('GETUP-PLAYER-ROLL %s fall=%d pressed=%s chest_over=%.0f refell=%s mode=%s', name, fall,
                tostring(pressedAt ~= nil), chestOver, tostring(refell), mode()))
            testing.expect(pressedAt ~= nil, 'the player never started to get up')
            testing.expect(not refell, 'the player fell again after the dodge key')
            testing.expect((chestOver < -15) == case.rolls, 'chest over pelvis ' .. chestOver .. ' after the dodge key')
        end
    end)
end

testing.registerGlobalTest('GETUP-FILM-STRIKE tired heavy enemy strikes back while rising', function()
    runGetUpReactCase({
        label = 'GETUP-FILM-STRIKE',
        rank = 'master',
        foeSkills = { acrobatics = 10, agility = 35, speed = 35, strength = 95 },
        falls = 2,
        attack = true,
        thirdPerson = true,
        camDist = 230,
        camPitch = 0.24,
        restoreRatio = 0.12,
        postStandWait = 2.0,
    })
end)

-- Spawn a flat ~154x154 platform at z >= 380 above OpenMW Ragdoll Test Floor (drop > 350 on all sides).
local function spawnLedgePlatform(cell, centerXY, targetTopZ)
    local plat = world.createObject('crate_01_empty', 1)
    plat:teleport(cell, util.vector3(centerXY.x, centerXY.y, targetTopZ - 60))
    coroutine.yield()
    local bb0 = plat:getBoundingBox()
    local w0 = math.max(1, bb0.halfSize.x * 2)
    local scale = 154.0 / w0
    plat:setScale(scale)
    coroutine.yield()
    local bb1 = plat:getBoundingBox()
    local top1 = bb1.center.z + bb1.halfSize.z
    local dz = targetTopZ - top1
    plat:teleport(cell, util.vector3(centerXY.x, centerXY.y, plat.position.z + dz))
    coroutine.yield()
    local bb = plat:getBoundingBox()
    local topZ = bb.center.z + bb.halfSize.z
    print(string.format('LEDGE_PLATFORM id=%s center=%.1f,%.1f,%.1f size=%.1fx%.1fx%.1f top_z=%.1f',
        plat.recordId, bb.center.x, bb.center.y, bb.center.z,
        bb.halfSize.x * 2, bb.halfSize.y * 2, bb.halfSize.z * 2, topZ))
    return plat, bb.center, bb.halfSize, topZ
end

local function runLedgeFightCase(opts)
    local types = require('openmw.types')
    local player = world.players[1]
    local cell = opts.cell or 'OpenMW Ragdoll Test Floor'
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)

    local plat, platCenter, platHalf, topZ
    local playerStart, foeStart, playerYaw, foeYaw
    if opts.platform then
        local centerXY = util.vector3(600, -1400, 0)
        player:teleport(cell, util.vector3(600, -1100, 0), { onGround = true, rotation = util.transform.rotateZ(0) })
        wait(0.8)
        plat, platCenter, platHalf, topZ = spawnLedgePlatform(cell, centerXY, 420)
        playerStart = util.vector3(platCenter.x, platCenter.y - 36, topZ + 12)
        foeStart = util.vector3(platCenter.x, platCenter.y + 34, topZ + 12)
        playerYaw, foeYaw = 0, math.pi
    else
        -- Balmora narrow bridge over the Odai (same as NAV-BRIDGE-01)
        playerStart = util.vector3(-19320, -14896, 400)
        foeStart = util.vector3(-19405, -14896, 400)
        playerYaw, foeYaw = -math.pi / 2, math.pi / 2
    end

    player:teleport(cell, playerStart, { onGround = true, rotation = util.transform.rotateZ(playerYaw) })
    wait(1.0)
    local playerWeapon = opts.playerWeapon or 'iron dagger'
    if not types.Actor.inventory(player):find(playerWeapon) then
        world.createObject(playerWeapon, 1):moveInto(types.Actor.inventory(player))
    end
    wait(0.2)
    player:sendEvent('threatArm', { weapon = playerWeapon, skills = { shortblade = 50, longblade = 50 } })
    player:sendEvent('awningHealth', { value = 10000 })
    player:sendEvent('awningFatigue', {})
    if opts.thirdPerson then
        player:sendEvent('awningCamera', { thirdPerson = true, distance = opts.camDist or 260, pitch = opts.camPitch or 0.28 })
    end

    local record = world.createRecord(types.NPC.createRecordDraft({
        template = types.NPC.record(player),
        name = opts.label .. ' foe',
        isEssential = false, isPersistent = false, isRespawning = false,
    }))
    local foe = world.createObject(record.id)
    world.createObject('iron longsword', 1):moveInto(types.Actor.inventory(foe))
    foe:teleport(cell, foeStart, { onGround = true, rotation = util.transform.rotateZ(foeYaw) })
    foe:addScript('duelist.lua')
    wait(0.3)
    local config = {
        weapon = 'iron longsword', health = 5000, fight = 90,
        level = 12, longblade = 45, block = 40, strength = 65, agility = 90,
        endurance = 75, speed = 85, willpower = 70, luck = 60, acrobatics = 85,
    }
    if opts.foeSkills then
        for k, v in pairs(opts.foeSkills) do config[k] = v end
    end
    foe:sendEvent('duelDuelistConfigure', config)
    wait(1.0)
    ragdoll.setPowered(player, true)
    ragdoll.setPowered(foe, true)
    wait(1.0)
    local deckZ = foe.position.z
    ragdoll.setCombatTarget(foe, player)
    if ragdoll.targetLockState().locked then ragdoll.pressTargetLock() end
    ragdoll.prepareMouseInput()

    local held = false
    local function cutDown()
        if not held then ragdoll.injectMouseInput(0, 0, true, 1); held = true end
    end
    local function cutUp()
        if held then ragdoll.injectMouseInput(0, 0, false, 1); held = false end
    end

    local duration = opts.duration or 40.0
    local start = core.getSimulationTime()
    local nextCut, cutEnd, refresh = start + 0.6, nil, start
    local leftCount, wasOff, minZ = 0, false, deckZ
    local nextKnockAt = opts.knockAt
    local knocksDone = 0
    local foeAnchor, stillSince, maxStill = foe.position, start, 0
    local foeSt0 = ragdoll.getState(foe)
    local atk0 = (foeSt0 and foeSt0.strikeResults and foeSt0.strikeResults.attacks) or 0

    while core.getSimulationTime() - start < duration do
        local now = core.getSimulationTime()
        local elapsed = now - start
        if now - refresh >= 2.0 then
            refresh = now
            ragdoll.setCombatTarget(foe, player)
            player:sendEvent('awningFatigue', {})
            foe:sendEvent('duelistFatigue', { ratio = 0.95 })
        end
        -- Optional knockdown during the platform fight (for get-up roll test/film)
        if nextKnockAt and elapsed >= nextKnockAt and knocksDone < (opts.knockCount or 1) then
            local fm = (ragdoll.getState(foe) and ragdoll.getState(foe).controller and ragdoll.getState(foe).controller.mode) or ''
            if fm ~= 'falling' and fm ~= 'fallen' and fm ~= 'getting_up' and fm ~= 'blend_back' then
                foe:sendEvent('duelistFatigue', { value = -60 })
            else
                knocksDone = knocksDone + 1
                nextKnockAt = elapsed + (opts.knockSpacing or 10.0)
                wait(0.55)
                foe:sendEvent('duelistFatigue', { ratio = 1.0 })
            end
        end

        local diff = foe.position - player.position
        local dist = math.sqrt(diff.x ^ 2 + diff.y ^ 2)
        local bearing = math.atan2(diff.x, diff.y)
        local yawErr = wrapAngle(bearing - player.rotation:getYaw())
        local yawRate = clamp(yawErr * 10, -10, 10)
        -- Keep player safely inside the platform/bridge center while pressing enemy
        local moveFwd = 0
        if not opts.platform then
            if math.abs(yawErr) < 0.6 then
                if dist > 86 then moveFwd = 0.65
                elseif dist < 48 then moveFwd = -0.35 end
            end
        else
            local toCenter = util.vector3(platCenter.x - player.position.x, platCenter.y - player.position.y, 0)
            local pOff = toCenter:length()
            if pOff > 46 then
                local fwd = util.vector3(math.sin(player.rotation:getYaw()), math.cos(player.rotation:getYaw()), 0)
                moveFwd = (toCenter:normalize() * fwd) > 0 and 0.55 or -0.55
            elseif math.abs(yawErr) < 0.6 and dist > 78 then
                moveFwd = 0.45
            end
        end
        player:sendEvent('touchWalk', { value = moveFwd, side = 0, run = false, yawRate = yawRate })

        if not held and now >= nextCut and dist <= 135 and math.abs(yawErr) < 0.65 then
            cutDown()
            ragdoll.injectMouseInput(160, 0, true, 1)
            cutEnd = now + 0.34
        end
        if held and cutEnd and now >= cutEnd then
            ragdoll.injectMouseInput(-180, 0, true, 1)
            cutUp()
            nextCut = now + (opts.cutPeriod or 1.05)
            cutEnd = nil
        end

        local fpos = foe.position
        minZ = math.min(minZ, fpos.z)
        local isOff = opts.platform and (fpos.z < deckZ - 90) or (fpos.z < 120)
        if isOff and not wasOff then
            leftCount = leftCount + 1
            wasOff = true
            local fs = ragdoll.getState(foe)
            local mode = fs and fs.controller and fs.controller.mode or 'none'
            print(string.format('%s_LEFT_PLATFORM t=%.2f pos=%.1f,%.1f,%.1f deck_z=%.1f mode=%s',
                opts.label, elapsed, fpos.x, fpos.y, fpos.z, deckZ, mode))
            -- Return enemy to platform so we can keep counting over the full 40 s.
            cutUp()
            foe:teleport(cell, foeStart, { onGround = true, rotation = util.transform.rotateZ(foeYaw) })
            wait(0.6)
            ragdoll.setCombatTarget(foe, player)
            foeAnchor, stillSince = foe.position, core.getSimulationTime()
        elseif not isOff then
            wasOff = false
            local moved = util.vector3(fpos.x - foeAnchor.x, fpos.y - foeAnchor.y, 0):length()
            if moved >= 10 then
                foeAnchor, stillSince = fpos, now
            else
                maxStill = math.max(maxStill, now - stillSince)
            end
        end
        coroutine.yield()
    end
    cutUp()
    player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
    local foeSt = ragdoll.getState(foe)
    local sr = foeSt and foeSt.strikeResults or {}
    local attacks = (sr.attacks or 0) - atk0
    print(string.format('%s_SUMMARY duration=%.1f deck_z=%.1f min_z=%.1f left_platform=%d attacks=%d touched=%d max_still=%.2f',
        opts.label, duration, deckZ, minZ, leftCount, attacks, sr.touched or 0, maxStill))
    ragdoll.setPowered(foe, false)
    foe:remove()
    if plat and plat:isValid() then plat:remove() end
    ragdoll.setPowered(player, false)
    wait(0.3)
end

testing.registerGlobalTest('LEDGE-PLAT-01 enemy on 150-wide platform 40s', function()
    runLedgeFightCase({
        label = 'LEDGE-PLAT-01',
        platform = true,
        duration = 40.0,
        playerWeapon = 'iron dagger',
        cutPeriod = 1.0,
    })
end)

testing.registerGlobalTest('LEDGE-BRIDGE-01 enemy on narrow bridge 40s', function()
    runLedgeFightCase({
        label = 'LEDGE-BRIDGE-01',
        cell = '',
        platform = false,
        duration = 40.0,
        playerWeapon = 'iron dagger',
        cutPeriod = 1.0,
    })
end)

testing.registerGlobalTest('LEDGE-GETUP-PLAT-01 platform fight with get-up roll attempts', function()
    runLedgeFightCase({
        label = 'LEDGE-GETUP-PLAT-01',
        platform = true,
        duration = 32.0,
        playerWeapon = 'iron dagger',
        cutPeriod = 0.70,
        knockAt = 5.0,
        knockCount = 3,
        knockSpacing = 8.5,
        thirdPerson = true,
        camDist = 270,
        camPitch = 0.28,
        foeSkills = { acrobatics = 95, agility = 95, speed = 90, strength = 45 },
    })
end)

testing.registerGlobalTest('LEDGE-CREA-01 rat and hunger evade on 150-wide platform', function()
    local types = require('openmw.types')
    local player = world.players[1]
    local cell = 'OpenMW Ragdoll Test Floor'
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    player:teleport(cell, util.vector3(600, -1100, 0), { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(0.8)
    local plat, platCenter, _, topZ = spawnLedgePlatform(cell, util.vector3(600, -1400, 0), 420)
    local playerWeapon = 'iron dagger'
    if not types.Actor.inventory(player):find(playerWeapon) then
        world.createObject(playerWeapon, 1):moveInto(types.Actor.inventory(player))
    end
    wait(0.2)
    player:sendEvent('threatArm', { weapon = playerWeapon, skills = { shortblade = 30 } })
    player:sendEvent('awningHealth', { value = 10000 })
    player:sendEvent('awningFatigue', {})
    player:teleport(cell, util.vector3(platCenter.x, platCenter.y - 35, topZ + 12),
        { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(0.8)
    ragdoll.setPowered(player, true)
    wait(0.8)
    ragdoll.prepareMouseInput()

    for _, spec in ipairs({ { id = 'rat', swings = 18 }, { id = 'hunger', swings = 10 } }) do
        local crea = world.createObject(spec.id, 1)
        local creaStart = util.vector3(platCenter.x, platCenter.y + 42, topZ + 12)
        crea:teleport(cell, creaStart, { onGround = true, rotation = util.transform.rotateZ(math.pi) })
        crea:addScript('duelist.lua')
        wait(0.3)
        crea:sendEvent('duelDuelistConfigure', { health = 5000, fight = 90 })
        ragdoll.setCombatTarget(crea, player)
        wait(0.5)
        local deckZ = crea.position.z
        local leftCount, minZ = 0, deckZ
        for s = 1, spec.swings do
            ragdoll.setCombatTarget(crea, player)
            local diff = crea.position - player.position
            local bearing = math.atan2(diff.x, diff.y)
            local yawErr = wrapAngle(bearing - player.rotation:getYaw())
            player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = clamp(yawErr * 10, -10, 10) })
            wait(0.25)
            -- Wind up toward creature to trigger reactive evade, then turn/cancel without striking it
            ragdoll.injectMouseInput(140, 0, true, 1)
            wait(0.45)
            ragdoll.injectMouseInput(0, 0, false, 1)
            wait(0.95, function()
                minZ = math.min(minZ, crea.position.z)
            end)
            if crea.position.z < deckZ - 90 then
                leftCount = leftCount + 1
                print(string.format('LEDGE-CREA-01_LEFT creature=%s swing=%d pos=%.1f,%.1f,%.1f deck_z=%.1f',
                    spec.id, s, crea.position.x, crea.position.y, crea.position.z, deckZ))
                crea:teleport(cell, creaStart, { onGround = true, rotation = util.transform.rotateZ(math.pi) })
                wait(0.5)
            end
        end
        player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
        print(string.format('LEDGE-CREA-01_SUMMARY creature=%s swings=%d deck_z=%.1f min_z=%.1f left_platform=%d',
            spec.id, spec.swings, deckZ, minZ, leftCount))
        crea:remove()
        wait(0.3)
    end
    if plat and plat:isValid() then plat:remove() end
    ragdoll.setPowered(player, false)
    wait(0.3)
end)

testing.registerGlobalTest('LEDGE-SHOVE-01 shove still knocks enemy off platform', function()
    local types = require('openmw.types')
    local player = world.players[1]
    local cell = 'OpenMW Ragdoll Test Floor'
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    player:teleport(cell, util.vector3(600, -1100, 0), { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(0.8)
    local plat, platCenter, _, topZ = spawnLedgePlatform(cell, util.vector3(600, -1400, 0), 420)
    player:sendEvent('awningHealth', { value = 10000 })
    player:sendEvent('awningFatigue', {})
    player:teleport(cell, util.vector3(platCenter.x, platCenter.y - 25, topZ + 12),
        { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(0.8)
    local record = world.createRecord(types.NPC.createRecordDraft({
        template = types.NPC.record(player),
        name = 'LEDGE-SHOVE-01 foe',
        isEssential = false, isPersistent = false, isRespawning = false,
    }))
    local foe = world.createObject(record.id)
    world.createObject('iron longsword', 1):moveInto(types.Actor.inventory(foe))
    foe:teleport(cell, util.vector3(platCenter.x, platCenter.y + 42, topZ + 12),
        { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    foe:addScript('duelist.lua')
    wait(0.3)
    foe:sendEvent('duelDuelistConfigure', { weapon = 'iron longsword', health = 5000, fight = 90, strength = 45, agility = 50 })
    wait(0.8)
    ragdoll.setPowered(player, true)
    ragdoll.setPowered(foe, true)
    wait(0.8)
    local deckZ = foe.position.z
    local knockedOff = false
    for rep = 1, 5 do
        local diff = foe.position - player.position
        local yawErr = wrapAngle(math.atan2(diff.x, diff.y) - player.rotation:getYaw())
        player:sendEvent('touchWalk', { value = 0.6, side = 0, run = true, yawRate = clamp(yawErr * 10, -10, 10) })
        wait(0.20)
        ragdoll.shove(player)
        player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
        wait(1.2, function()
            if foe.position.z < deckZ - 90 then knockedOff = true end
        end)
        if knockedOff then break end
    end
    print(string.format('LEDGE-SHOVE-01_SUMMARY deck_z=%.1f end_z=%.1f knocked_off=%s', deckZ, foe.position.z, tostring(knockedOff)))
    ragdoll.setPowered(foe, false)
    foe:remove()
    if plat and plat:isValid() then plat:remove() end
    ragdoll.setPowered(player, false)
    wait(0.3)
    testing.expect(knockedOff, 'real shove failed to knock enemy off platform')
end)

-- Part A: Fast player approaches & circling against level 35 (strong) and level 50 (master) enemies.
-- Target ground speeds ~300, 500, 800, 1200 u/s using Morrowind's own Speed & Athletics stats (no teleporting mid-pass).
local fastSpeedSpecs = {
    { tag = 300, speed = 35, athletics = 10 },
    { tag = 500, speed = 90, athletics = 68 },
    { tag = 800, speed = 180, athletics = 95 },
    { tag = 1200, speed = 330, athletics = 100 },
}

local function runFastApproachCase(opts)
    local types = require('openmw.types')
    local player = world.players[1]
    local cell = 'OpenMW Ragdoll Test Floor'
    local foeBase = util.vector3(600, -900, 0)
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)

    player:teleport(cell, foeBase + util.vector3(0, -450, 0), { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(1.0)
    player:sendEvent('awningHealth', { value = 10000 })
    player:sendEvent('awningFatigue', {})
    local playerWeapon = 'iron longsword'
    if not types.Actor.inventory(player):find(playerWeapon) then
        world.createObject(playerWeapon, 1):moveInto(types.Actor.inventory(player))
    end
    wait(0.2)
    player:sendEvent('threatArm', { weapon = playerWeapon, skills = { longblade = 70 } })
    if opts.thirdPerson then
        player:sendEvent('awningCamera', { thirdPerson = true, distance = opts.camDist or 260, pitch = opts.camPitch or 0.22 })
    end

    local record = world.createRecord(types.NPC.createRecordDraft({
        template = types.NPC.record(player),
        name = opts.label .. ' ' .. opts.rank,
        isEssential = false, isPersistent = false, isRespawning = false,
    }))
    local foe = world.createObject(record.id)
    local foeWeapon = opts.foeWeapon or 'iron longsword'
    world.createObject(foeWeapon, 1):moveInto(types.Actor.inventory(foe))
    foe:teleport(cell, foeBase, { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    foe:addScript('duelist.lua')
    wait(0.3)
    local config = { weapon = foeWeapon, health = 5000, fight = 90 }
    for k, v in pairs(ranks[opts.rank]) do config[k] = v end
    if opts.foeSkills then
        for k, v in pairs(opts.foeSkills) do config[k] = v end
    end
    foe:sendEvent('duelDuelistConfigure', config)
    wait(1.0)
    ragdoll.setPowered(player, true)
    ragdoll.setPowered(foe, true)
    wait(1.0)
    if ragdoll.targetLockState().locked then ragdoll.pressTargetLock() end

    local specs = opts.speeds or fastSpeedSpecs
    local passes = opts.passes or 5
    for _, sp in ipairs(specs) do
        player:sendEvent('awningSpeedStats', { speed = sp.speed, athletics = sp.athletics, strength = 200 })
        local swungCount, touchedCount, fellCount, oddSpinCount = 0, 0, 0, 0
        local sumFaceOff, faceSamples = 0, 0
        local sumPeakSpeed = 0

        for pass = 1, passes do
            -- Reset positions between passes (never during a pass)
            player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
            local startDist = sp.tag >= 800 and 780 or 540
            local sideOffset = (pass % 2 == 1) and 42 or -42 -- graze past enemy within blade reach without body-ramming
            foe:teleport(cell, foeBase, { onGround = true, rotation = util.transform.rotateZ(math.pi) })
            player:teleport(cell, foeBase + util.vector3(sideOffset, -startDist, 0),
                { onGround = true, rotation = util.transform.rotateZ(0) })
            player:sendEvent('awningFatigue', {})
            foe:sendEvent('duelistFatigue', { ratio = 1.0 })
            wait(0.75)
            ragdoll.setCombatTarget(foe, player)
            wait(0.25)

            local st0 = ragdoll.getState(foe)
            local sr0 = st0 and st0.strikeResults or {}
            local atk0, touch0, guard0 = sr0.attacks or 0, sr0.touched or 0, sr0.guarded or 0
            local hp0 = types.Actor.stats.dynamic.health(player).current

            local passStart = core.getSimulationTime()
            local prevPos, prevT = player.position, passStart
            local prevFoeYaw = foe.rotation:getYaw()
            local peakSpeed, minDist = 0, math.huge
            local swungApproach, cutFaceErrDeg = false, -1
            local fell, maxYawStepDeg = false, 0
            local passedFoe = false

            -- Run straight north (+Y) past the enemy from -startDist to +260
            local maxTime = math.max(2.2, (startDist + 320) / math.max(200, sp.tag) + 1.2)
            while core.getSimulationTime() - passStart < maxTime do
                local now = core.getSimulationTime()
                local dt = math.max(1e-4, now - prevT)
                local pPos = player.position
                local fPos = foe.position
                local spd = util.vector3(pPos.x - prevPos.x, pPos.y - prevPos.y, 0):length() / dt
                if pPos.y < fPos.y + 40 and pPos.y > foeBase.y - startDist + 140 then
                    peakSpeed = math.max(peakSpeed, spd)
                end
                prevPos, prevT = pPos, now

                -- Steer gently onto the straight line x = foeBase.x + sideOffset, heading +Y (yaw = 0)
                local aimPt = util.vector3(foeBase.x + sideOffset, math.max(pPos.y + 220, foeBase.y + 340), pPos.z)
                local wantYaw = math.atan2(aimPt.x - pPos.x, aimPt.y - pPos.y)
                local yawErr = wrapAngle(wantYaw - player.rotation:getYaw())
                player:sendEvent('touchWalk', { value = 1, side = 0, run = true, yawRate = clamp(yawErr * 10, -10, 10) })

                local dist = util.vector3(pPos.x - fPos.x, pPos.y - fPos.y, 0):length()
                minDist = math.min(minDist, dist)

                local foeYaw = foe.rotation:getYaw()
                local yawStepDeg = math.deg(math.abs(wrapAngle(foeYaw - prevFoeYaw)))
                maxYawStepDeg = math.max(maxYawStepDeg, yawStepDeg)
                prevFoeYaw = foeYaw

                local st = ragdoll.getState(foe)
                local mode = st and st.controller and st.controller.mode or ''
                if mode == 'falling' or mode == 'fallen' then fell = true end
                local sr = st and st.strikeResults or {}
                local curAtk = sr.attacks or 0
                local atkStage = st and st.attackStage or ''
                local attacking = (atkStage == 'wind' or atkStage == 'cut') or curAtk > atk0
                if attacking and not swungApproach and (pPos.y <= fPos.y + 110 or dist <= 130) then
                    swungApproach = true
                end
                if (atkStage == 'cut' or (curAtk > atk0 and cutFaceErrDeg < 0)) and cutFaceErrDeg < 0 then
                    local toP = util.vector3(pPos.x - fPos.x, pPos.y - fPos.y, 0)
                    local bear = math.atan2(toP.x, toP.y)
                    cutFaceErrDeg = math.deg(math.abs(wrapAngle(bear - foeYaw)))
                end

                if pPos.y >= foeBase.y + 260 then
                    passedFoe = true
                    break
                end
                coroutine.yield()
            end
            player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
            -- Brief settle to catch strike result tally if cut just finished
            wait(0.25)
            local st1 = ragdoll.getState(foe)
            local sr1 = st1 and st1.strikeResults or {}
            local dAtk = (sr1.attacks or 0) - atk0
            local dTouch = (sr1.touched or 0) - touch0
            local dGuard = (sr1.guarded or 0) - guard0
            local dHp = hp0 - types.Actor.stats.dynamic.health(player).current
            local oddSpin = maxYawStepDeg >= 25.0
            if swungApproach or dAtk > 0 then swungCount = swungCount + 1 end
            if dTouch > 0 or dHp > 0.01 then touchedCount = touchedCount + 1 end
            if fell then fellCount = fellCount + 1 end
            if oddSpin then oddSpinCount = oddSpinCount + 1 end
            if cutFaceErrDeg >= 0 then sumFaceOff = sumFaceOff + cutFaceErrDeg; faceSamples = faceSamples + 1 end
            sumPeakSpeed = sumPeakSpeed + peakSpeed
            print(string.format('%s_PASS rank=%s weap=%s target_spd=%d pass=%d peak_spd=%.0f min_dist=%.0f swung=%s atk=%d touched=%d guarded=%d hp_lost=%.0f face_off_deg=%.1f max_yaw_step=%.1f fell=%s odd_spin=%s',
                opts.label, opts.rank, foeWeapon, sp.tag, pass, peakSpeed, minDist, tostring(swungApproach or dAtk > 0),
                dAtk, dTouch, dGuard, dHp, cutFaceErrDeg, maxYawStepDeg, tostring(fell), tostring(oddSpin)))
        end
        local avgFace = faceSamples > 0 and (sumFaceOff / faceSamples) or -1
        print(string.format('%s_SUMMARY rank=%s weap=%s target_spd=%d avg_peak_spd=%.0f swung=%d/%d touched=%d/%d avg_face_off_deg=%.1f fell=%d odd_spin=%d',
            opts.label, opts.rank, foeWeapon, sp.tag, sumPeakSpeed / passes, swungCount, passes, touchedCount, passes, avgFace, fellCount, oddSpinCount))
    end
    player:sendEvent('awningSpeedStats', nil)
    ragdoll.setPowered(foe, false)
    foe:remove()
    ragdoll.setPowered(player, false)
    wait(0.3)
end

testing.registerGlobalTest('FAST-PASS-35 level 35 longsword fast approaches', function()
    runFastApproachCase({ label = 'FAST-PASS-35', rank = 'strong', foeWeapon = 'iron longsword' })
end)

testing.registerGlobalTest('FAST-PASS-50 level 50 longsword fast approaches', function()
    runFastApproachCase({ label = 'FAST-PASS-50', rank = 'master', foeWeapon = 'iron longsword' })
end)

testing.registerGlobalTest('FAST-PASS-SPEAR level 35 spear fast approaches', function()
    runFastApproachCase({ label = 'FAST-PASS-SPEAR', rank = 'strong', foeWeapon = 'iron spear', foeSkills = { spear = 90 } })
end)

testing.registerGlobalTest('FAST-FILM-800 filmed 800 approach against level 50', function()
    runFastApproachCase({
        label = 'FAST-FILM-800', rank = 'master', foeWeapon = 'iron longsword',
        speeds = { { tag = 800, speed = 180, athletics = 95 } },
        passes = 3, thirdPerson = true, camDist = 260, camPitch = 0.22,
    })
end)

testing.registerGlobalTest('FAST-CIRCLE-01 circling enemy at 500 and 800', function()
    local types = require('openmw.types')
    local player = world.players[1]
    local cell = 'OpenMW Ragdoll Test Floor'
    local foeBase = util.vector3(600, -900, 0)
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    player:teleport(cell, foeBase + util.vector3(0, -110, 0), { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(1.0)
    player:sendEvent('awningHealth', { value = 10000 })
    player:sendEvent('awningFatigue', {})
    local playerWeapon = 'iron longsword'
    if not types.Actor.inventory(player):find(playerWeapon) then
        world.createObject(playerWeapon, 1):moveInto(types.Actor.inventory(player))
    end
    wait(0.2)
    player:sendEvent('threatArm', { weapon = playerWeapon, skills = { longblade = 70 } })
    ragdoll.setPowered(player, true)
    wait(0.8)

    for _, rank in ipairs({ 'strong', 'master' }) do
        for _, sp in ipairs({ { tag = 500, speed = 100, athletics = 75 }, { tag = 800, speed = 195, athletics = 100 } }) do
            local record = world.createRecord(types.NPC.createRecordDraft({
                template = types.NPC.record(player),
                name = 'FAST-CIRCLE ' .. rank .. ' ' .. sp.tag,
                isEssential = false, isPersistent = false, isRespawning = false,
            }))
            local foe = world.createObject(record.id)
            world.createObject('iron longsword', 1):moveInto(types.Actor.inventory(foe))
            foe:teleport(cell, foeBase, { onGround = true, rotation = util.transform.rotateZ(math.pi) })
            foe:addScript('duelist.lua')
            wait(0.3)
            local config = { weapon = 'iron longsword', health = 5000, fight = 90 }
            for k, v in pairs(ranks[rank]) do config[k] = v end
            foe:sendEvent('duelDuelistConfigure', config)
            wait(0.8)
            ragdoll.setPowered(foe, true)
            wait(0.8)
            player:teleport(cell, foeBase + util.vector3(0, -95, 0), { onGround = true, rotation = util.transform.rotateZ(0) })
            player:sendEvent('awningSpeedStats', { speed = sp.speed, athletics = sp.athletics, strength = 200 })
            player:sendEvent('awningFatigue', {})
            wait(0.5)
            ragdoll.setCombatTarget(foe, player)
            if not ragdoll.targetLockState().locked then ragdoll.pressTargetLock() end

            local st0 = ragdoll.getState(foe)
            local sr0 = st0 and st0.strikeResults or {}
            local atk0, touch0 = sr0.attacks or 0, sr0.touched or 0
            local hp0 = types.Actor.stats.dynamic.health(player).current
            local start, prevT, prevPos = core.getSimulationTime(), core.getSimulationTime(), player.position
            local prevFoeYaw = foe.rotation:getYaw()
            local sumSpd, nSpd, maxYawStep, fell = 0, 0, 0, false
            local faceSum, faceN = 0, 0

            while core.getSimulationTime() - start < 12.0 do
                local now = core.getSimulationTime()
                local dt = math.max(1e-4, now - prevT)
                local pPos, fPos = player.position, foe.position
                local spd = util.vector3(pPos.x - prevPos.x, pPos.y - prevPos.y, 0):length() / dt
                if now - start > 0.5 then sumSpd = sumSpd + spd; nSpd = nSpd + 1 end
                prevPos, prevT = pPos, now

                local diff = fPos - pPos
                local dist = math.sqrt(diff.x ^ 2 + diff.y ^ 2)
                local side = (math.floor((now - start) / 4.0) % 2 == 0) and 1 or -1
                local fwd = dist > 115 and 0.45 or (dist < 70 and -0.35 or 0)
                player:sendEvent('touchWalk', { value = fwd, side = side, run = true, yawRate = false })

                local foeYaw = foe.rotation:getYaw()
                maxYawStep = math.max(maxYawStep, math.deg(math.abs(wrapAngle(foeYaw - prevFoeYaw))))
                prevFoeYaw = foeYaw
                local bear = math.atan2(pPos.x - fPos.x, pPos.y - fPos.y)
                faceSum = faceSum + math.deg(math.abs(wrapAngle(bear - foeYaw)))
                faceN = faceN + 1
                local st = ragdoll.getState(foe)
                local mode = st and st.controller and st.controller.mode or ''
                if mode == 'falling' or mode == 'fallen' then fell = true end
                coroutine.yield()
            end
            player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
            if ragdoll.targetLockState().locked then ragdoll.pressTargetLock() end
            local st1 = ragdoll.getState(foe)
            local sr1 = st1 and st1.strikeResults or {}
            print(string.format('FAST-CIRCLE-01 rank=%s target_spd=%d avg_spd=%.0f attacks=%d touched=%d hp_lost=%.0f avg_face_off=%.1f max_yaw_step=%.1f fell=%s',
                rank, sp.tag, nSpd > 0 and (sumSpd / nSpd) or 0, (sr1.attacks or 0) - atk0, (sr1.touched or 0) - touch0,
                hp0 - types.Actor.stats.dynamic.health(player).current, faceN > 0 and (faceSum / faceN) or -1,
                maxYawStep, tostring(fell)))
            ragdoll.setPowered(foe, false)
            foe:remove()
            wait(0.3)
        end
    end
    player:sendEvent('awningSpeedStats', nil)
    ragdoll.setPowered(player, false)
    wait(0.3)
end)

local questScanData
local function dumpScriptVars(obj)
    local sc = world.mwscript.getLocalScript(obj, world.players[1])
    if not sc then return 'none' end
    local parts = { sc.recordId .. '(run=' .. tostring(sc.isRunning) .. ')' }
    for k, v in pairs(sc.variables) do
        parts[#parts + 1] = string.format('%s=%.2f', tostring(k), tonumber(v) or 0)
    end
    return table.concat(parts, ' ')
end

testing.registerGlobalTest('QUEST-PROBE-01 inspect cells and bosses', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)

    -- 1. Check records
    local recChecks = {
        { 'weapon', 'sunder', types.Weapon.records['sunder'] },
        { 'weapon', 'keening', types.Weapon.records['keening'] },
        { 'armor', 'wraithguard', types.Armor.records['wraithguard'] },
        { 'creature', 'heart_akulakhan', types.Creature.records['heart_akulakhan'] },
        { 'creature', 'dagoth_ur_1', types.Creature.records['dagoth_ur_1'] },
        { 'creature', 'dagoth_ur_2', types.Creature.records['dagoth_ur_2'] },
        { 'creature', 'dagoth vemyn', types.Creature.records['dagoth vemyn'] },
        { 'creature', 'ash_ghoul', types.Creature.records['ash_ghoul'] },
        { 'creature', 'ascended_sleeper', types.Creature.records['ascended_sleeper'] },
    }
    for _, c in ipairs(recChecks) do
        local r = c[3]
        if r then
            print(string.format('PROBE_REC kind=%s id=%s found=true name="%s" model="%s" reach=%s',
                c[1], c[2], tostring(r.name), tostring(r.model), tostring(r.reach)))
        else
            print(string.format('PROBE_REC kind=%s id=%s found=false', c[1], c[2]))
        end
    end

    local q = types.Player.quests(player)['c3_destroydagoth']
    print(string.format('PROBE_QUEST c3_destroydagoth exists=%s stage=%s',
        tostring(q ~= nil), q and tostring(q.stage) or 'nil'))

    -- 2. Check cells
    local cellNames = { "Akulakhan's Chamber", "Dagoth Ur, Facility Cavern", "Vemynal, Hall of Torque" }
    for _, cname in ipairs(cellNames) do
        local ok, cell = pcall(world.getCellByName, cname)
        print(string.format('PROBE_CELL name="%s" ok=%s exists=%s', cname, tostring(ok), tostring(ok and cell ~= nil)))
        if ok and cell then
            local objs = cell:getAll()
            print(string.format('PROBE_CELL_COUNT name="%s" objects=%d', cname, #objs))
            for _, obj in ipairs(objs) do
                if types.Creature.objectIsInstance(obj) or types.NPC.objectIsInstance(obj)
                    or types.Door.objectIsInstance(obj) or types.Activator.objectIsInstance(obj) then
                    local rid = obj.recordId
                    local isInteresting = types.Creature.objectIsInstance(obj) or types.NPC.objectIsInstance(obj)
                        or rid:find('dagoth') or rid:find('akulakhan') or rid:find('heart') or rid:find('door')
                        or rid:find('crank') or rid:find('bridge') or rid:find('forcefield')
                    if isInteresting then
                        local pos = obj.position
                        local bb = obj:getBoundingBox()
                        local hp = types.Actor.objectIsInstance(obj) and types.Actor.stats.dynamic.health(obj).current or -1
                        print(string.format('PROBE_OBJ cell="%s" type=%s id=%s pos=%.1f,%.1f,%.1f bb_c=%.1f,%.1f,%.1f bb_h=%.1f,%.1f,%.1f hp=%.0f enabled=%s sc=%s',
                            cname, tostring(obj.type), rid, pos.x, pos.y, pos.z,
                            bb.center.x, bb.center.y, bb.center.z,
                            bb.halfSize.x, bb.halfSize.y, bb.halfSize.z,
                            hp, tostring(obj.enabled), dumpScriptVars(obj)))
                    end
                end
            end
        end
    end

    -- 3. Teleport into Akulakhan's Chamber and scan walkable ground around Heart
    local okA, cellA = pcall(world.getCellByName, "Akulakhan's Chamber")
    if okA and cellA then
        local heart
        for _, obj in ipairs(cellA:getAll(types.Creature)) do
            if obj.recordId == 'heart_akulakhan' then heart = obj; break end
        end
        if heart then
            player:teleport("Akulakhan's Chamber", heart.position + util.vector3(0, -160, 40))
            wait(1.0)
            local hpos = heart.position
            local hbb = heart:getBoundingBox()
            print(string.format('PROBE_HEART_LIVE pos=%.1f,%.1f,%.1f bb_c=%.1f,%.1f,%.1f bb_h=%.1f,%.1f,%.1f sc=%s',
                hpos.x, hpos.y, hpos.z, hbb.center.x, hbb.center.y, hbb.center.z,
                hbb.halfSize.x, hbb.halfSize.y, hbb.halfSize.z, dumpScriptVars(heart)))
            questScanData = nil
            player:sendEvent('questScanGround', {
                cx = hpos.x, cy = hpos.y, cz = hpos.z,
                radii = { 45, 65, 85, 105, 130, 160, 200 },
                angles = 16,
            })
            local deadline = core.getRealTime() + 10
            while not questScanData and core.getRealTime() < deadline do coroutine.yield() end
            if questScanData then
                for _, pt in ipairs(questScanData) do
                    if pt.nz > 0.7 and pt.z > hpos.z - 250 then
                        print(string.format('PROBE_GROUND r=%d deg=%d pos=%.1f,%.1f,%.1f dz=%.1f nz=%.2f',
                            pt.r, pt.deg, pt.x, pt.y, pt.z, pt.z - hpos.z, pt.nz))
                    end
                end
            end
        end
    end

    -- 4. Teleport into Facility Cavern and inspect dagoth_ur_1 live
    local okF, cellF = pcall(world.getCellByName, "Dagoth Ur, Facility Cavern")
    if okF and cellF then
        local d1
        for _, obj in ipairs(cellF:getAll(types.Creature)) do
            if obj.recordId == 'dagoth_ur_1' then d1 = obj; break end
        end
        if d1 then
            player:teleport("Dagoth Ur, Facility Cavern", d1.position + util.vector3(0, -250, 20), { onGround = true })
            wait(1.0)
            print(string.format('PROBE_D1_LIVE pos=%.1f,%.1f,%.1f hp=%.0f/%.0f sc=%s',
                d1.position.x, d1.position.y, d1.position.z,
                types.Actor.stats.dynamic.health(d1).current,
                types.Actor.stats.dynamic.health(d1).base,
                dumpScriptVars(d1)))
        end
    end
end)

local function heartFindInCell(cell, recordId)
    local types = require('openmw.types')
    for _, obj in ipairs(cell:getAll(types.Creature)) do
        if obj.recordId == recordId then return obj end
    end
    return nil
end

local function heartReadVars(heart)
    local sc = world.mwscript.getLocalScript(heart, world.players[1])
    if not sc then return { sunderhit = -1, keeninghit = -1, counthits = -1, countsays = -1, doonce = -1, running = false } end
    return {
        sunderhit = tonumber(sc.variables['sunderhit']) or 0,
        keeninghit = tonumber(sc.variables['keeninghit']) or 0,
        counthits = tonumber(sc.variables['counthits']) or 0,
        countsays = tonumber(sc.variables['countsays']) or 0,
        doonce = tonumber(sc.variables['doonce']) or 0,
        running = sc.isRunning,
    }
end

local function heartGlobalDestroyed(player)
    local ok, gv = pcall(world.mwscript.getGlobalVariables, player)
    if not ok or not gv then return -1 end
    return tonumber(gv['HeartDestroyed']) or tonumber(gv['heartdestroyed']) or 0
end

local function heartEnsureItems(player)
    local types = require('openmw.types')
    local inv = types.Actor.inventory(player)
    for _, id in ipairs({ 'wraithguard', 'sunder', 'keening' }) do
        if not inv:find(id) then
            world.createObject(id, 1):moveInto(inv)
        end
    end
end

local function heartFaceTarget(player, targetPos, duration)
    local t0 = core.getSimulationTime()
    while core.getSimulationTime() - t0 < (duration or 0.35) do
        local diff = targetPos - player.position
        local bearing = math.atan2(diff.x, diff.y)
        local err = wrapAngle(bearing - player.rotation:getYaw())
        player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = clamp(err * 12, -12, 12) })
        if math.abs(err) < 0.04 then break end
        coroutine.yield()
    end
    player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
end

local function heartWalkUp(player, target, stopDist, maxSec)
    local t0 = core.getSimulationTime()
    local stuckT, lastDist = 0, 1e9
    local prevT = t0
    while core.getSimulationTime() - t0 < (maxSec or 4.0) do
        local now = core.getSimulationTime()
        local dt = now - prevT
        prevT = now
        local diff = target.position - player.position
        local dist2d = math.sqrt(diff.x ^ 2 + diff.y ^ 2)
        local bearing = math.atan2(diff.x, diff.y)
        local err = wrapAngle(bearing - player.rotation:getYaw())
        if stopDist and dist2d <= stopDist then
            break
        end
        player:sendEvent('touchWalk', { value = 1, side = 0, run = false, yawRate = clamp(err * 10, -10, 10) })
        if math.abs(dist2d - lastDist) < 0.4 then
            stuckT = stuckT + dt
            if stuckT >= 0.45 then break end
        else
            stuckT = 0
            lastDist = dist2d
        end
        coroutine.yield()
    end
    player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
    wait(0.25)
    local diff = target.position - player.position
    return math.sqrt(diff.x ^ 2 + diff.y ^ 2)
end

local function questPlainClick(waitAfter)
    ragdoll.injectMouseInput(0, 0, true, 1)
    wait(0.06)
    ragdoll.injectMouseInput(0, 0, false, 1)
    wait(waitAfter or 0.95)
end

local function questDragStroke(wx, wy, cx, cy, windSec, cutSec, waitAfter)
    ragdoll.injectMouseInput(0, 0, true, 1)
    wait(0.10)
    for _, leg in ipairs({
        { x = wx, y = wy, sec = windSec or 0.30 },
        { x = cx, y = cy, sec = cutSec or 0.22 },
    }) do
        local t0, sx, sy = core.getSimulationTime(), 0, 0
        while core.getSimulationTime() - t0 < leg.sec do
            local f = math.min(1, (core.getSimulationTime() - t0) / leg.sec)
            local nx, ny = math.floor(leg.x * f), math.floor(leg.y * f)
            if nx ~= sx or ny ~= sy then
                ragdoll.injectMouseInput(nx - sx, ny - sy)
                sx, sy = nx, ny
            end
            coroutine.yield()
        end
        if leg.x ~= sx or leg.y ~= sy then
            ragdoll.injectMouseInput(leg.x - sx, leg.y - sy)
        end
    end
    ragdoll.injectMouseInput(0, 0, false, 1)
    wait(waitAfter or 0.60)
end

local function runHeartCase(opts)
    local types = require('openmw.types')
    local player = world.players[1]
    local cellName = "Akulakhan's Chamber"
    local cell = world.getCellByName(cellName)
    testing.expect(cell ~= nil, "Akulakhan's Chamber cell not found")
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)

    heartEnsureItems(player)
    local heart = heartFindInCell(cell, 'heart_akulakhan')
    testing.expect(heart ~= nil, 'heart_akulakhan not found')
    local dagoth2 = heartFindInCell(cell, 'dagoth_ur_2')

    -- Start on the walkable stone basin on the bridge (south) side of the Heart
    local startPos = util.vector3(-11.6, 3690.0, -240.0)
    player:teleport(cellName, startPos, { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(1.0)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', {
        rightGauntlet = 'wraithguard',
        weapon = 'sunder',
        clearLeft = true,
        skills = { bluntweapon = 80, shortblade = 80, longblade = 80 },
        attributes = { strength = 80, agility = 80, speed = 60, endurance = 80 },
        stance = true,
    })
    player:sendEvent('questCamera', {
        thirdPerson = opts.thirdPerson == true,
        distance = opts.camDist or 240,
        pitch = opts.pitch or 0.0,
    })
    wait(0.8)
    ragdoll.setPowered(player, true)
    wait(0.8)
    ragdoll.prepareMouseInput()

    local h0 = heart.position
    local hp0 = types.Actor.stats.dynamic.health(heart).current
    local qBefore = types.Player.quests(player)['c3_destroydagoth']
    local stage0 = qBefore and qBefore.stage or -1
    local equip = types.Actor.getEquipment(player)
    local rg = equip[types.Actor.EQUIPMENT_SLOT.RightGauntlet]
    local rw = equip[types.Actor.EQUIPMENT_SLOT.CarriedRight]
    local stInit = ragdoll.getState(player)
    local weapLen = stInit and stInit.weapon and stInit.weapon.length or -1
    print(string.format('%s_INIT heart_pos=%.1f,%.1f,%.1f heart_hp=%.0f q_stage=%d destroyed=%d wraithguard=%s weap=%s weap_len=%.1f',
        opts.label, h0.x, h0.y, h0.z, hp0, stage0, heartGlobalDestroyed(player),
        rg and rg.recordId or 'none', rw and rw.recordId or 'none', weapLen))

    -- Walk up naturally from the bridge approach to a real standing spot right in front of the Heart (stopDist=65, just outside its ~58u mesh radius)
    local contactDist = heartWalkUp(player, heart, opts.stopDist or 65, 4.0)
    heartFaceTarget(player, heart.position, 0.35)
    print(string.format('%s_APPROACH player=%.1f,%.1f,%.1f heart=%.1f,%.1f,%.1f dist2d=%.1f dz=%.1f',
        opts.label, player.position.x, player.position.y, player.position.z,
        heart.position.x, heart.position.y, heart.position.z,
        contactDist, player.position.z - heart.position.z))

    local dragCycles = {
        { 1800, 0, -3000, 0 },     -- forehand slash
        { -1800, 0, 3000, 0 },     -- backhand slash
        { 0, -1800, 0, 3000 },     -- overhead chop
    }
    local function doSwing(idx)
        player:sendEvent('awningFatigue', {})
        if opts.mode == 'click' then
            questPlainClick(0.95)
        else
            local c = dragCycles[(idx - 1) % #dragCycles + 1]
            questDragStroke(c[1], c[2], c[3], c[4], 0.30, 0.22, 0.65)
        end
    end

    -- Phase 1: Strike with Sunder once
    local sunderSwings, sunderLanded = 0, false
    local prevHeartPos = heart.position
    for i = 1, (opts.maxSunderSwings or 12) do
        heartFaceTarget(player, heart.position, 0.20)
        sunderSwings = i
        local hpBefore = types.Actor.stats.dynamic.health(heart).current
        doSwing(i)
        local v = heartReadVars(heart)
        local hPos = heart.position
        local moved = (hPos - h0):length()
        local stepMoved = (hPos - prevHeartPos):length()
        prevHeartPos = hPos
        local d2d = math.sqrt((hPos.x - player.position.x) ^ 2 + (hPos.y - player.position.y) ^ 2)
        local hpNow = types.Actor.stats.dynamic.health(heart).current
        local qStage = types.Player.quests(player)['c3_destroydagoth'].stage
        print(string.format('%s_SWING phase=sunder n=%d dist2d=%.1f hp=%.0f(d=%.0f) sunderhit=%d keeninghit=%d counthits=%d q=%d heart_moved=%.1f(step=%.1f) heart_pos=%.1f,%.1f,%.1f enabled=%s',
            opts.label, i, d2d, hpNow, hpBefore - hpNow, v.sunderhit, v.keeninghit, v.counthits, qStage,
            moved, stepMoved, hPos.x, hPos.y, hPos.z, tostring(heart.enabled)))
        if v.sunderhit >= 1 then
            sunderLanded = true
            break
        end
    end

    -- Phase 2: Switch to Keening and strike 5 times
    player:sendEvent('questEquip', { weapon = 'keening', stance = true })
    wait(1.1)
    local stKeen = ragdoll.getState(player)
    local keenLen = stKeen and stKeen.weapon and stKeen.weapon.length or -1
    print(string.format('%s_KEENING_EQUIP weap=%s weap_len=%.1f',
        opts.label, stKeen and stKeen.weapon and stKeen.weapon.recordId or 'none', keenLen))
    local keeningSwings, keeningHits = 0, 0
    local swingsPerHit = {}
    local swingsSinceHit = 0
    local reapproaches = 0
    local prevCount = heartReadVars(heart).keeninghit
    local prevCountHits = heartReadVars(heart).counthits
    for i = 1, (opts.maxKeeningSwings or 35) do
        if not heart:isValid() or not heart.enabled or types.Actor.stats.dynamic.health(heart).current <= 0 then
            break
        end
        local qNow = types.Player.quests(player)['c3_destroydagoth'].stage
        if qNow >= 20 or heartGlobalDestroyed(player) >= 1 then
            break
        end
        heartFaceTarget(player, heart.position, 0.20)
        keeningSwings = i
        swingsSinceHit = swingsSinceHit + 1
        local hpBefore = types.Actor.stats.dynamic.health(heart).current
        doSwing(i)
        local valid = heart:isValid()
        local enabled = valid and heart.enabled or false
        local v = valid and heartReadVars(heart) or { sunderhit = 1, keeninghit = prevCount, counthits = prevCountHits }
        local hPos = valid and heart.position or prevHeartPos
        local moved = (hPos - h0):length()
        local stepMoved = (hPos - prevHeartPos):length()
        prevHeartPos = hPos
        local d2d = math.sqrt((hPos.x - player.position.x) ^ 2 + (hPos.y - player.position.y) ^ 2)
        local hpNow = valid and types.Actor.stats.dynamic.health(heart).current or 0
        local qStage = types.Player.quests(player)['c3_destroydagoth'].stage
        local destroyed = heartGlobalDestroyed(player)
        local hitAdvanced = (v.keeninghit > prevCount) or (v.counthits > prevCountHits) or (qStage >= 20) or (destroyed >= 1) or (not enabled)
        if hitAdvanced then
            keeningHits = keeningHits + 1
            swingsPerHit[#swingsPerHit + 1] = tostring(swingsSinceHit)
            swingsSinceHit = 0
            prevCount = v.keeninghit
            prevCountHits = v.counthits
        end
        print(string.format('%s_SWING phase=keening n=%d dist2d=%.1f hp=%.0f(d=%.0f) sunderhit=%d keeninghit=%d counthits=%d q=%d destroyed=%d heart_moved=%.1f(step=%.1f) heart_pos=%.1f,%.1f,%.1f enabled=%s',
            opts.label, i, d2d, hpNow, hpBefore - hpNow, v.sunderhit, v.keeninghit, v.counthits, qStage, destroyed,
            moved, stepMoved, hPos.x, hPos.y, hPos.z, tostring(enabled)))
        if qStage >= 20 or destroyed >= 1 or not enabled then
            break
        end
        -- If 4 consecutive swings missed and Heart drifted farther than initial contact, record and walk back up
        if swingsSinceHit == 4 and d2d > contactDist + 6 and opts.allowChase ~= false then
            reapproaches = reapproaches + 1
            local newDist = heartWalkUp(player, heart, nil, 3.0)
            print(string.format('%s_REAPPROACH count=%d old_dist=%.1f new_dist=%.1f heart_moved=%.1f',
                opts.label, reapproaches, d2d, newDist, moved))
        end
    end

    -- Wait for Morrowind's Heart destruction sequence to play out (C3_DestroyDagoth journal, Heart disabled, Dagoth Ur 2 death)
    local postWait = opts.postWait or 8
    local waitT0 = core.getSimulationTime()
    local lastLog = -10
    while core.getSimulationTime() - waitT0 < postWait do
        local elapsed = core.getSimulationTime() - waitT0
        local qNow = types.Player.quests(player)['c3_destroydagoth'].stage
        local hEn = heart:isValid() and heart.enabled or false
        local d2Hp = (dagoth2 and dagoth2:isValid()) and types.Actor.stats.dynamic.health(dagoth2).current or -1
        local d2En = (dagoth2 and dagoth2:isValid()) and dagoth2.enabled or false
        if elapsed - lastLog >= 2.0 or qNow >= 20 then
            lastLog = elapsed
            print(string.format('%s_POST t=%.1f q=%d destroyed=%d heart_en=%s d2_hp=%.0f d2_en=%s',
                opts.label, elapsed, qNow, heartGlobalDestroyed(player), tostring(hEn), d2Hp, tostring(d2En)))
            print(string.format('%s_POST_SC heart=[%s] d2=[%s]',
                opts.label,
                heart:isValid() and dumpScriptVars(heart) or 'gone',
                (dagoth2 and dagoth2:isValid()) and dumpScriptVars(dagoth2) or 'gone'))
            if qNow >= 20 and not hEn then break end
        end
        coroutine.yield()
    end
    -- Check if walking toward the chamber exit / dagoth destroy detector triggers C3_DestroyDagoth 20 (vanilla Morrowind!)
    if heartGlobalDestroyed(player) >= 1 and types.Player.quests(player)['c3_destroydagoth'].stage < 20 then
        ragdoll.setPowered(player, false)
        wait(0.2)
        player:teleport(cellName, util.vector3(100.0, 1326.0, 1740.0), { onGround = true })
        wait(3.0)
        local qAfterDet = types.Player.quests(player)['c3_destroydagoth'].stage
        local d2HpDet = (dagoth2 and dagoth2:isValid()) and types.Actor.stats.dynamic.health(dagoth2).current or -1
        local d2EnDet = (dagoth2 and dagoth2:isValid()) and dagoth2.enabled or false
        print(string.format('%s_DETECTOR q=%d destroyed=%d heart_en=%s d2_hp=%.0f d2_en=%s d2_sc=[%s]',
            opts.label, qAfterDet, heartGlobalDestroyed(player),
            tostring(heart:isValid() and heart.enabled), d2HpDet, tostring(d2EnDet),
            (dagoth2 and dagoth2:isValid()) and dumpScriptVars(dagoth2) or 'gone'))
        -- Also check EndGame global script and key globals
        local eg = world.mwscript.getGlobalScript('EndGame', player)
        print(string.format('%s_ENDGAME script=%s', opts.label, eg and (eg.recordId .. ' run=' .. tostring(eg.isRunning)) or 'none'))
    end
    local qFinal = types.Player.quests(player)['c3_destroydagoth'].stage
    local destroyedFinal = heartGlobalDestroyed(player)
    local vFinal = heart:isValid() and heartReadVars(heart) or { sunderhit = -1, keeninghit = -1, counthits = -1 }
    local d2Hp = (dagoth2 and dagoth2:isValid()) and types.Actor.stats.dynamic.health(dagoth2).current or -1
    local d2Enabled = (dagoth2 and dagoth2:isValid()) and dagoth2.enabled or false
    local hMovedFinal = heart:isValid() and (heart.position - h0):length() or -1
    print(string.format('%s_SUMMARY mode=%s sunder_landed=%s sunder_swings=%d keening_hits=%d keening_swings=%d swings_per_hit=%s reapproaches=%d q_stage=%d destroyed=%d sunderhit=%d keeninghit=%d counthits=%d heart_enabled=%s heart_moved=%.1f dagoth2_hp=%.0f dagoth2_enabled=%s',
        opts.label, opts.mode, tostring(sunderLanded), sunderSwings, keeningHits, keeningSwings,
        table.concat(swingsPerHit, ','), reapproaches, qFinal, destroyedFinal,
        vFinal.sunderhit, vFinal.keeninghit, vFinal.counthits, tostring(heart:isValid() and heart.enabled),
        hMovedFinal, d2Hp, tostring(d2Enabled)))

    ragdoll.injectMouseInput(0, 0, false, 1)
    ragdoll.setPowered(player, false)
    wait(0.3)
end

testing.registerGlobalTest('HEART-01-CLICK Akulakhan Chamber plain clicks', function()
    runHeartCase({ label = 'HEART-CLICK', mode = 'click', thirdPerson = false })
end)

testing.registerGlobalTest('HEART-01-DRAG Akulakhan Chamber mouse drags', function()
    runHeartCase({ label = 'HEART-DRAG', mode = 'drag', thirdPerson = false })
end)

testing.registerGlobalTest('HEART-01-FILM Akulakhan Chamber filmed drags', function()
    runHeartCase({ label = 'HEART-FILM', mode = 'drag', thirdPerson = true, camDist = 210, pitch = 0.12, postWait = 3 })
end)

testing.registerGlobalTest('HEART-01-SPOTS Akulakhan Chamber reach spots', function()
    local types = require('openmw.types')
    local player = world.players[1]
    local cellName = "Akulakhan's Chamber"
    local cell = world.getCellByName(cellName)
    testing.expect(cell ~= nil, "Akulakhan's Chamber cell not found")
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)

    heartEnsureItems(player)
    local heart = heartFindInCell(cell, 'heart_akulakhan')
    testing.expect(heart ~= nil, 'heart_akulakhan not found')

    player:teleport(cellName, util.vector3(-11.6, 3690.0, -240.0), { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(1.0)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', {
        rightGauntlet = 'wraithguard',
        weapon = 'keening',
        clearLeft = true,
        skills = { bluntweapon = 80, shortblade = 80 },
        attributes = { strength = 80, agility = 80, speed = 60, endurance = 80 },
        stance = true,
    })
    player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
    wait(0.8)
    ragdoll.setPowered(player, true)
    wait(0.8)
    ragdoll.prepareMouseInput()

    local h0 = heart.position
    -- Probe exact Actor collision capsule surface around the Heart (horizontal rays at z = h0.z + 30, +80, +130)
    -- and inspect dagoth_ur_2 and detector scripts
    local dagoth2 = heartFindInCell(cell, 'dagoth_ur_2')
    if dagoth2 then
        print('HEART-SPOT_D2_SC ' .. dumpScriptVars(dagoth2))
    end
    for _, obj in ipairs(cell:getAll(types.Activator)) do
        local sc = world.mwscript.getLocalScript(obj, player)
        if sc then
            print('HEART-SPOT_ACT_SC id=' .. obj.recordId .. ' ' .. dumpScriptVars(obj))
        end
    end
    -- Test 6 directions around the Heart at realistic standing distances (dist2d = 50, 70, 90, 110, 130)
    -- plus natural walk-up stop distance. Use Keening BEFORE Sunder so Heart stays alive during sweep!
    local spots = {
        { name = 'south_bridge', deg = 180 },
        { name = 'east',         deg = 90  },
        { name = 'north',        deg = 0   },
        { name = 'west',         deg = 270 },
    }
    for _, weapon in ipairs({ 'keening', 'sunder' }) do
        player:sendEvent('questEquip', { weapon = weapon, stance = true })
        wait(1.0)
        for _, sp in ipairs(spots) do
            local rad = math.rad(sp.deg)
            for _, targetDist in ipairs({ 45, 65, 85, 105, 125 }) do
                local pos = util.vector3(h0.x + targetDist * math.sin(rad), h0.y + targetDist * math.cos(rad), h0.z + 10)
                local faceYaw = math.atan2(h0.x - pos.x, h0.y - pos.y)
                ragdoll.setPowered(player, false)
                wait(0.1)
                player:teleport(cellName, pos, { onGround = true, rotation = util.transform.rotateZ(faceYaw) })
                wait(0.25)
                ragdoll.setPowered(player, true)
                wait(0.35)
                heartFaceTarget(player, heart.position, 0.20)
                local hBefore = heart.position
                local vBefore = heartReadVars(heart)
                local d2d = math.sqrt((hBefore.x - player.position.x) ^ 2 + (hBefore.y - player.position.y) ^ 2)
                player:sendEvent('awningFatigue', {})
                print(string.format('HEART-SPOT_TRY weap=%s spot=%s target_r=%d mode=click dist2d=%.1f dz=%.1f',
                    weapon, sp.name, targetDist, d2d, player.position.z - hBefore.z))
                questPlainClick(0.85)
                local vAfterClick = heartReadVars(heart)

                local hMid = heart.position
                local d2dDrag = math.sqrt((hMid.x - player.position.x) ^ 2 + (hMid.y - player.position.y) ^ 2)
                player:sendEvent('awningFatigue', {})
                print(string.format('HEART-SPOT_TRY weap=%s spot=%s target_r=%d mode=drag dist2d=%.1f dz=%.1f',
                    weapon, sp.name, targetDist, d2dDrag, player.position.z - hMid.z))
                questDragStroke(1800, 0, -3000, 0, 0.30, 0.22, 0.55)
                local vAfterDrag = heartReadVars(heart)

                print(string.format('HEART-SPOT_END weap=%s spot=%s target_r=%d dist2d=%.1f sunder=%d->%d->%d says=%d->%d->%d moved_total=%.1f',
                    weapon, sp.name, targetDist, d2d, vBefore.sunderhit, vAfterClick.sunderhit, vAfterDrag.sunderhit,
                    vBefore.countsays, vAfterClick.countsays, vAfterDrag.countsays,
                    (heart.position - h0):length()))
            end
        end
    end
    ragdoll.injectMouseInput(0, 0, false, 1)
    ragdoll.setPowered(player, false)
    wait(0.3)
end)

local function bossFightOne(opts)
    local types = require('openmw.types')
    local player = world.players[1]
    local target = opts.target
    local hp = function(a) return types.Actor.stats.dynamic.health(a).current end
    local hpBase = function(a) return types.Actor.stats.dynamic.health(a).base end

    local pHp0 = hp(player)
    local tHp0 = hp(target)
    local tPos0 = target.position
    print(string.format('%s_START id=%s hp=%.0f/%.0f pos=%.1f,%.1f,%.1f sc=[%s]',
        opts.label, target.recordId, tHp0, hpBase(target), tPos0.x, tPos0.y, tPos0.z, dumpScriptVars(target)))

    local dragCycles = {
        { 1800, 0, -3000, 0 },
        { -1800, 0, 3000, 0 },
        { 0, -1800, 0, 3000 },
    }

    -- Helper: walk toward target until within desired distance
    local function closeIn(wantDist, maxSec)
        local t0 = core.getSimulationTime()
        while core.getSimulationTime() - t0 < (maxSec or 3.5) do
            if not target:isValid() or types.Actor.isDead(target) or not target.enabled then break end
            local diff = target.position - player.position
            local d2 = math.sqrt(diff.x ^ 2 + diff.y ^ 2)
            local bear = math.atan2(diff.x, diff.y)
            local err = wrapAngle(bear - player.rotation:getYaw())
            if d2 <= wantDist then
                player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = clamp(err * 12, -12, 12) })
                if math.abs(err) < 0.15 then break end
            else
                player:sendEvent('touchWalk', { value = 1, side = 0, run = d2 > 140, yawRate = clamp(err * 10, -10, 10) })
            end
            coroutine.yield()
        end
        player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
    end

    -- Phase A: Provoke if needed (optional opener) and wait for boss to hit the player
    if opts.provokeFirst then
        closeIn(85, 3.0)
        questDragStroke(1800, 0, -3000, 0, 0.28, 0.20, 0.45)
    end
    ragdoll.setCombatTarget(target, player)
    local waitHitStart = core.getSimulationTime()
    local playerHitByBoss, playerHpLost = false, 0
    local pHpBeforeWait = hp(player)
    local refreshT = waitHitStart
    while core.getSimulationTime() - waitHitStart < (opts.waitBossHitSec or 10.0) do
        if not target:isValid() or types.Actor.isDead(target) then break end
        if core.getSimulationTime() - refreshT > 2.0 then
            refreshT = core.getSimulationTime()
            ragdoll.setCombatTarget(target, player)
        end
        local diff = target.position - player.position
        local d2 = math.sqrt(diff.x ^ 2 + diff.y ^ 2)
        local bear = math.atan2(diff.x, diff.y)
        local err = wrapAngle(bear - player.rotation:getYaw())
        player:sendEvent('touchWalk', { value = d2 > 95 and 1 or 0, side = 0, run = false, yawRate = clamp(err * 8, -8, 8) })
        local lost = pHpBeforeWait - hp(player)
        if lost > 0.5 then
            playerHitByBoss = true
            playerHpLost = lost
            break
        end
        coroutine.yield()
    end
    player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
    print(string.format('%s_BOSS_HIT_PLAYER hit=%s player_hp_lost=%.1f boss_hp=%.0f dist=%.1f',
        opts.label, tostring(playerHitByBoss), playerHpLost,
        target:isValid() and hp(target) or -1,
        target:isValid() and (target.position - player.position):length() or -1))

    -- Phase B: Player attacks boss with real mouse drags until death fires (or maxSwings)
    local swings, hitsLanded, totalBossDmg, minBossHp = 0, 0, 0, hp(target)
    local died = false
    for i = 1, (opts.maxSwings or 30) do
        if not target:isValid() or types.Actor.isDead(target) or not target.enabled then
            died = true
            break
        end
        player:sendEvent('awningFatigue', {})
        if hp(player) < 2000 then player:sendEvent('awningHealth', { value = 5000 }) end
        closeIn(opts.attackDist or 82, 2.5)
        if not target:isValid() or types.Actor.isDead(target) or not target.enabled then
            died = true
            break
        end
        local hpB = hp(target)
        local pHpB = hp(player)
        swings = i
        local c = dragCycles[(i - 1) % #dragCycles + 1]
        questDragStroke(c[1], c[2], c[3], c[4], 0.28, 0.20, 0.45)
        local pDelta = pHpB - hp(player)
        if pDelta > 0.5 then
            playerHitByBoss = true
            playerHpLost = playerHpLost + pDelta
        end
        local valid = target:isValid()
        local hpA = valid and hp(target) or 0
        local deadNow = (not valid) or types.Actor.isDead(target) or (not target.enabled)
        local dmg = math.max(0, hpB - hpA)
        if dmg > 0.5 then
            hitsLanded = hitsLanded + 1
            totalBossDmg = totalBossDmg + dmg
        end
        minBossHp = math.min(minBossHp, hpA)
        print(string.format('%s_SWING n=%d dist=%.1f boss_hp=%.0f->%.0f(dmg=%.1f) dead=%s enabled=%s',
            opts.label, i, valid and (target.position - player.position):length() or -1,
            hpB, hpA, dmg, tostring(deadNow), tostring(valid and target.enabled)))
        if deadNow then
            died = true
            break
        end
    end
    wait(0.6)
    local finalDead = (not target:isValid()) or types.Actor.isDead(target) or (not target.enabled)
    print(string.format('%s_SUMMARY id=%s player_hit_boss=%s hits=%d swings=%d boss_dmg=%.1f min_hp=%.0f boss_hit_player=%s player_dmg=%.1f dead=%s enabled=%s sc=[%s]',
        opts.label, target.recordId, tostring(hitsLanded > 0), hitsLanded, swings, totalBossDmg, minBossHp,
        tostring(playerHitByBoss), playerHpLost, tostring(finalDead or died),
        tostring(target:isValid() and target.enabled),
        target:isValid() and dumpScriptVars(target) or 'gone'))
    return {
        playerHitBoss = hitsLanded > 0,
        bossHitPlayer = playerHitByBoss,
        dead = finalDead or died,
        hits = hitsLanded,
        swings = swings,
        bossDmg = totalBossDmg,
        playerDmg = playerHpLost,
    }
end

testing.registerGlobalTest('BOSS-01-DAGOTH Facility Cavern and Akulakhan Dagoth Ur', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    heartEnsureItems(player)

    -- 1. Dagoth Ur 1 in Dagoth Ur, Facility Cavern
    local cellF = world.getCellByName("Dagoth Ur, Facility Cavern")
    testing.expect(cellF ~= nil, "Dagoth Ur, Facility Cavern not found")
    local d1 = heartFindInCell(cellF, 'dagoth_ur_1')
    testing.expect(d1 ~= nil, 'dagoth_ur_1 not found')

    local doorA, doorB, loadDoor0, loadDoor1, sparkles
    for _, obj in ipairs(cellF:getAll()) do
        if obj.recordId == 'akula door a' then doorA = obj
        elseif obj.recordId == 'akula door b' then doorB = obj
        elseif obj.recordId == 'door_dwrv_double00' then loadDoor0 = obj
        elseif obj.recordId == 'door_dwrv_double01' then loadDoor1 = obj
        elseif obj.recordId == 'dagoth ur death sparkles' then sparkles = obj end
    end
    local function doorInfo(d)
        if not d or not d:isValid() then return 'none' end
        local p = d.position
        local yaw = d.rotation:getYaw()
        return string.format('pos=%.1f,%.1f,%.1f yaw=%.3f en=%s', p.x, p.y, p.z, yaw, tostring(d.enabled))
    end
    print(string.format('BOSS-D1_DOORS_BEFORE a=[%s] b=[%s] load0_en=%s load0_dest=%s sparkles_en=%s',
        doorInfo(doorA), doorInfo(doorB),
        tostring(loadDoor0 and loadDoor0.enabled),
        loadDoor0 and types.Door.destCell(loadDoor0) and types.Door.destCell(loadDoor0).name or 'none',
        tostring(sparkles and sparkles.enabled)))

    player:teleport("Dagoth Ur, Facility Cavern", d1.position + util.vector3(0, -160, 10),
        { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(1.0)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', {
        rightGauntlet = 'wraithguard',
        weapon = 'sunder',
        clearLeft = true,
        skills = { bluntweapon = 80, longblade = 80, shortblade = 80 },
        attributes = { strength = 80, agility = 80, speed = 60, endurance = 80 },
        stance = true,
    })
    player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
    wait(0.8)
    ragdoll.setPowered(player, true)
    wait(0.8)
    ragdoll.prepareMouseInput()

    local r1 = bossFightOne({
        label = 'BOSS-D1',
        target = d1,
        provokeFirst = true,
        waitBossHitSec = 10.0,
        maxSwings = 25,
        attackDist = 85,
    })

    -- Observe handover to Akulakhan's Chamber for 10s
    for step = 1, 5 do
        wait(2.0)
        print(string.format('BOSS-D1_HANDOVER t=%d d1_dead=%s d1_en=%s d1_sc=[%s] a=[%s] b=[%s] sparkles_en=%s',
            step * 2,
            tostring((not d1:isValid()) or types.Actor.isDead(d1)),
            tostring(d1:isValid() and d1.enabled),
            d1:isValid() and dumpScriptVars(d1) or 'gone',
            doorInfo(doorA), doorInfo(doorB),
            tostring(sparkles and sparkles:isValid() and sparkles.enabled)))
    end

    ragdoll.injectMouseInput(0, 0, false, 1)
    ragdoll.setPowered(player, false)
    wait(0.4)

    -- 2. Dagoth Ur 2 in Akulakhan's Chamber
    local cellA = world.getCellByName("Akulakhan's Chamber")
    testing.expect(cellA ~= nil, "Akulakhan's Chamber not found")
    local d2 = heartFindInCell(cellA, 'dagoth_ur_2')
    testing.expect(d2 ~= nil, 'dagoth_ur_2 not found')

    player:teleport("Akulakhan's Chamber", d2.position + util.vector3(0, -160, 10),
        { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(1.0)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', { rightGauntlet = 'wraithguard', weapon = 'sunder', clearLeft = true, stance = true })
    wait(0.8)
    ragdoll.setPowered(player, true)
    wait(0.8)
    ragdoll.prepareMouseInput()

    local r2 = bossFightOne({
        label = 'BOSS-D2',
        target = d2,
        provokeFirst = false,
        waitBossHitSec = 10.0,
        maxSwings = 20,
        attackDist = 85,
    })

    ragdoll.injectMouseInput(0, 0, false, 1)
    ragdoll.setPowered(player, false)
    wait(0.3)
end)

testing.registerGlobalTest('BOSS-02-SIXTH Vemyn Ash Ghoul and Ascended Sleeper', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    heartEnsureItems(player)
    local weap = types.Weapon.records['silver longsword'] and 'silver longsword' or 'sunder'
    if not types.Actor.inventory(player):find(weap) then
        world.createObject(weap, 1):moveInto(types.Actor.inventory(player))
    end

    -- 1. Dagoth Vemyn in Vemynal, Hall of Torque
    local cellV = world.getCellByName("Vemynal, Hall of Torque")
    testing.expect(cellV ~= nil, "Vemynal, Hall of Torque not found")
    local vemyn = heartFindInCell(cellV, 'dagoth vemyn')
    testing.expect(vemyn ~= nil, 'dagoth vemyn not found')

    player:teleport("Vemynal, Hall of Torque", vemyn.position + util.vector3(0, 150, 10),
        { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    wait(1.0)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', {
        rightGauntlet = 'wraithguard',
        weapon = weap,
        clearLeft = true,
        skills = { longblade = 85, bluntweapon = 85, shortblade = 85 },
        attributes = { strength = 85, agility = 85, speed = 60, endurance = 85 },
        stance = true,
    })
    player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
    wait(0.8)
    ragdoll.setPowered(player, true)
    wait(0.8)
    ragdoll.prepareMouseInput()

    bossFightOne({
        label = 'BOSS-VEMYN',
        target = vemyn,
        provokeFirst = false,
        waitBossHitSec = 10.0,
        maxSwings = 25,
        attackDist = 90,
    })

    ragdoll.injectMouseInput(0, 0, false, 1)
    ragdoll.setPowered(player, false)
    wait(0.4)

    -- 2. Ash Ghoul and 3. Ascended Sleeper on OpenMW Ragdoll Test Floor (with duelist.lua for runtime Hit->_onHit)
    local floorCell, floorBase = 'OpenMW Ragdoll Test Floor', util.vector3(600, -900, 0)
    for _, spec in ipairs({
        { id = 'ash_ghoul', label = 'BOSS-GHOUL' },
        { id = 'ascended_sleeper', label = 'BOSS-SLEEPER' },
    }) do
        player:teleport(floorCell, floorBase, { onGround = true, rotation = util.transform.rotateZ(0) })
        wait(0.8)
        player:sendEvent('awningHealth', { value = 5000 })
        player:sendEvent('awningFatigue', {})
        player:sendEvent('questEquip', { weapon = weap, clearLeft = true, stance = true })
        local crea = world.createObject(spec.id, 1)
        crea:teleport(floorCell, floorBase + util.vector3(0, 170, 0),
            { onGround = true, rotation = util.transform.rotateZ(math.pi) })
        wait(0.6)
        ragdoll.setPowered(player, true)
        wait(0.8)
        ragdoll.prepareMouseInput()

        bossFightOne({
            label = spec.label,
            target = crea,
            provokeFirst = false,
            waitBossHitSec = 10.0,
            maxSwings = 30,
            attackDist = 95,
        })

        ragdoll.injectMouseInput(0, 0, false, 1)
        ragdoll.setPowered(player, false)
        if crea:isValid() then crea:remove() end
        wait(0.4)
    end
end)

testing.registerGlobalTest('BYSTANDER-01 neutral bystander beside 60s fight', function()
    local types = require('openmw.types')
    local player = world.players[1]
    local cell, floor = 'OpenMW Ragdoll Test Floor', util.vector3(600, -900, 0)
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)

    player:teleport(cell, floor, { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(1.0)
    player:sendEvent('awningHealth', { value = 20000 })
    player:sendEvent('awningFatigue', {})
    local pWeap = 'iron longsword'
    if not types.Actor.inventory(player):find(pWeap) then
        world.createObject(pWeap, 1):moveInto(types.Actor.inventory(player))
    end
    wait(0.2)
    player:sendEvent('threatArm', { weapon = pWeap, skills = { longblade = 60, block = 50 } })
    player:sendEvent('questCamera', { thirdPerson = true, distance = 260, pitch = 0.22 })

    -- Enemy: aggressive powered NPC with wide-sweeping steel claymore
    local enemyRec = world.createRecord(types.NPC.createRecordDraft({
        template = types.NPC.record(player),
        name = 'BYSTANDER-01 enemy',
        isEssential = false, isPersistent = false, isRespawning = false,
    }))
    local enemy = world.createObject(enemyRec.id)
    local enemyWeap = types.Weapon.records['steel claymore'] and 'steel claymore' or 'iron longsword'
    world.createObject(enemyWeap, 1):moveInto(types.Actor.inventory(enemy))
    enemy:teleport(cell, floor + util.vector3(0, 120, 0), { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    enemy:addScript('duelist.lua')

    -- Bystander 1: powered neutral NPC with AI enabled right beside the fight (+42 X, +35 Y)
    local by1Rec = world.createRecord(types.NPC.createRecordDraft({
        template = types.NPC.record(player),
        name = 'BYSTANDER-01 neutral powered',
        isEssential = false, isPersistent = false, isRespawning = false,
    }))
    local by1 = world.createObject(by1Rec.id)
    by1:teleport(cell, floor + util.vector3(42, 35, 0), { onGround = true, rotation = util.transform.rotateZ(-math.pi / 2) })
    by1:addScript('duelist.lua')

    -- Bystander 2: unpowered neutral NPC with AI enabled on the other flank (-45 X, +35 Y)
    local by2Rec = world.createRecord(types.NPC.createRecordDraft({
        template = types.NPC.record(player),
        name = 'BYSTANDER-01 neutral capsule',
        isEssential = false, isPersistent = false, isRespawning = false,
    }))
    local by2 = world.createObject(by2Rec.id)
    by2:teleport(cell, floor + util.vector3(-45, 35, 0), { onGround = true, rotation = util.transform.rotateZ(math.pi / 2) })
    by2:addScript('duelist.lua')

    wait(0.4)
    enemy:sendEvent('duelDuelistConfigure', {
        weapon = enemyWeap, health = 5000, fight = 100, level = 25,
        longblade = 85, strength = 80, agility = 75, endurance = 75, speed = 70, block = 60,
    })
    by1:sendEvent('duelDuelistConfigure', { unarmed = true, health = 100, fight = 0 })
    by2:sendEvent('duelDuelistConfigure', { unarmed = true, health = 100, fight = 0 })
    wait(0.8)

    ragdoll.setPowered(player, true)
    ragdoll.setPowered(enemy, true)
    ragdoll.setPowered(by1, true)
    -- Keep by2 unpowered to also exercise the capsule-strike path
    wait(0.8)

    ragdoll.setCombatTarget(enemy, player)
    local hp = function(a) return types.Actor.stats.dynamic.health(a).current end
    local pHp0, b1Hp0, b2Hp0 = hp(player), hp(by1), hp(by2)
    local b1Pos0, b2Pos0 = by1.position, by2.position
    local st0 = ragdoll.getState(enemy)
    local atk0 = (st0 and st0.strikeResults and st0.strikeResults.attacks) or 0
    local touch0 = (st0 and st0.strikeResults and st0.strikeResults.touched) or 0

    local start = core.getSimulationTime()
    local refreshAt, logAt = start, start
    local b1Falls, b1Was = 0, ''
    local b1MinDist, b2MinDist = 1e9, 1e9
    local b1Hits, b2Hits, b1PrevHp, b2PrevHp = 0, 0, b1Hp0, b2Hp0
    local pPrevHp, pHits = pHp0, 0

    while core.getSimulationTime() - start < 60.0 do
        local now = core.getSimulationTime()
        if now - refreshAt >= 2.0 then
            refreshAt = now
            ragdoll.setCombatTarget(enemy, player)
            player:sendEvent('awningFatigue', {})
            enemy:sendEvent('duelistFatigue', {})
            if hp(player) < 5000 then player:sendEvent('awningHealth', { value = 20000 }) end
        end
        -- Keep player anchored near origin between the two bystanders, facing the enemy so enemy swings right beside them
        local toEnemy = enemy.position - player.position
        local bear = math.atan2(toEnemy.x, toEnemy.y)
        local err = wrapAngle(bear - player.rotation:getYaw())
        local toHome = floor - player.position
        local homeDist = math.sqrt(toHome.x ^ 2 + toHome.y ^ 2)
        local fwd, side = 0, 0
        if homeDist > 25 then
            local yaw = player.rotation:getYaw()
            local fx, fy = math.sin(yaw), math.cos(yaw)
            local rx, ry = math.cos(yaw), -math.sin(yaw)
            fwd = clamp((toHome.x * fx + toHome.y * fy) / 25, -1, 1)
            side = clamp((toHome.x * rx + toHome.y * ry) / 25, -1, 1)
        end
        player:sendEvent('touchWalk', { value = fwd, side = side, run = false, yawRate = clamp(err * 8, -8, 8) })

        b1MinDist = math.min(b1MinDist, (enemy.position - by1.position):length())
        b2MinDist = math.min(b2MinDist, (enemy.position - by2.position):length())
        local s1 = ragdoll.getState(by1)
        local m1 = s1 and s1.controller and s1.controller.mode or ''
        if (m1 == 'falling' or m1 == 'fallen') and b1Was ~= 'falling' and b1Was ~= 'fallen' then
            b1Falls = b1Falls + 1
        end
        b1Was = m1

        local curP, curB1, curB2 = hp(player), hp(by1), hp(by2)
        if curP < pPrevHp - 0.5 then pHits = pHits + 1 end
        pPrevHp = curP
        if curB1 < b1PrevHp - 0.1 then b1Hits = b1Hits + 1 end
        b1PrevHp = curB1
        if curB2 < b2PrevHp - 0.1 then b2Hits = b2Hits + 1 end
        b2PrevHp = curB2

        if now - logAt >= 10.0 then
            logAt = now
            local stE = ragdoll.getState(enemy)
            local srE = stE and stE.strikeResults or {}
            print(string.format('BYSTANDER-01_TICK t=%.0f enemy_atk=%d enemy_touch=%d p_hits=%d b1_hp=%.1f(d=%.1f,falls=%d,dist=%.1f) b2_hp=%.1f(d=%.1f,dist=%.1f)',
                now - start, (srE.attacks or 0) - atk0, (srE.touched or 0) - touch0, pHits,
                curB1, b1Hp0 - curB1, b1Falls, (enemy.position - by1.position):length(),
                curB2, b2Hp0 - curB2, (enemy.position - by2.position):length()))
        end
        coroutine.yield()
    end

    player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
    local st1 = ragdoll.getState(enemy)
    local sr1 = st1 and st1.strikeResults or {}
    local b1Lost = b1Hp0 - hp(by1)
    local b2Lost = b2Hp0 - hp(by2)
    print(string.format('BYSTANDER-01_SUMMARY dur=60 weap=%s enemy_atk=%d enemy_touch=%d p_hits=%d b1_hp=%.1f/%.1f b1_lost=%.1f b1_hits=%d b1_dead=%s b1_falls=%d b1_min_dist=%.1f b1_moved=%.1f b2_hp=%.1f/%.1f b2_lost=%.1f b2_hits=%d b2_dead=%s b2_min_dist=%.1f b2_moved=%.1f',
        enemyWeap, (sr1.attacks or 0) - atk0, (sr1.touched or 0) - touch0, pHits,
        hp(by1), b1Hp0, b1Lost, b1Hits, tostring(types.Actor.isDead(by1)), b1Falls, b1MinDist, (by1.position - b1Pos0):length(),
        hp(by2), b2Hp0, b2Lost, b2Hits, tostring(types.Actor.isDead(by2)), b2MinDist, (by2.position - b2Pos0):length()))

    ragdoll.setPowered(enemy, false)
    ragdoll.setPowered(by1, false)
    ragdoll.setPowered(player, false)
    enemy:remove()
    by1:remove()
    by2:remove()
    wait(0.3)
end)

-- Part A pursuit regression cases: enemies must still chase over ledges (~110 u),
-- down steep Balmora stairs, into knee-deep Odai water (NPCs and creatures), and
-- onto a small 40 u crate/rock without freezing > 3 s while the player is out of reach.
local pursuitRanks = {
    [12] = {
        weapon = 'iron longsword', health = 5000, fight = 90, level = 12,
        longblade = 45, block = 40, strength = 65, agility = 80,
        endurance = 75, speed = 75, willpower = 70, luck = 60, acrobatics = 70,
    },
    [35] = {
        weapon = 'iron longsword', health = 5000, fight = 90, level = 35,
        longblade = 90, block = 75, strength = 85, agility = 85,
        endurance = 80, speed = 75, willpower = 80, luck = 65, acrobatics = 50,
    },
}

local function spawnSizedCrate(cell, centerXY, width, targetTopZ)
    local obj = world.createObject('crate_01_empty', 1)
    obj:teleport(cell, util.vector3(centerXY.x, centerXY.y, targetTopZ - 60))
    coroutine.yield()
    local bb0 = obj:getBoundingBox()
    local w0 = math.max(1, bb0.halfSize.x * 2)
    obj:setScale(width / w0)
    coroutine.yield()
    local bb1 = obj:getBoundingBox()
    local dz = targetTopZ - (bb1.center.z + bb1.halfSize.z)
    obj:teleport(cell, util.vector3(centerXY.x, centerXY.y, obj.position.z + dz))
    coroutine.yield()
    local bb = obj:getBoundingBox()
    return obj, bb.center, bb.halfSize, bb.center.z + bb.halfSize.z
end

local function spawnPursuitNpc(cell, pos, yaw, label, level)
    local types = require('openmw.types')
    local player = world.players[1]
    local record = world.createRecord(types.NPC.createRecordDraft({
        template = types.NPC.record(player),
        name = label,
        isEssential = false, isPersistent = false, isRespawning = false,
    }))
    local foe = world.createObject(record.id)
    world.createObject('iron longsword', 1):moveInto(types.Actor.inventory(foe))
    foe:teleport(cell, pos, { onGround = true, rotation = util.transform.rotateZ(yaw) })
    foe:addScript('duelist.lua')
    return foe
end

local function setupPursuitPlayer(cell, pos, yaw)
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    player:teleport(cell, pos, { onGround = true, rotation = util.transform.rotateZ(yaw) })
    wait(1.0)
    if not types.Actor.inventory(player):find('iron longsword') then
        world.createObject('iron longsword', 1):moveInto(types.Actor.inventory(player))
    end
    wait(0.2)
    player:sendEvent('threatArm', { weapon = 'iron longsword', skills = { longblade = 50 } })
    player:sendEvent('awningHealth', { value = 20000 })
    player:sendEvent('awningFatigue', {})
    if ragdoll.targetLockState().locked then ragdoll.pressTargetLock() end
    return player
end

local function runPursuitMonitor(opts)
    local types = require('openmw.types')
    local player = world.players[1]
    local foes = opts.foes
    local duration = opts.duration or 25.0
    local reachDist = opts.reachDist or 110.0
    local isCreature = opts.isCreature == true
    local hp = function(a) return types.Actor.stats.dynamic.health(a).current end

    local start = core.getSimulationTime()
    local refresh = start
    local prevHp = hp(player)
    local totalHpHits = 0
    local tracks = {}
    for i, f in ipairs(foes) do
        local st0 = not isCreature and ragdoll.getState(f) or nil
        local sr0 = st0 and st0.strikeResults or {}
        tracks[i] = {
            atk0 = sr0.attacks or 0,
            touch0 = sr0.touched or 0,
            firstAtk = nil,
            hpHits = 0,
            anchor = f.position,
            stillSince = start,
            maxStillFar = 0,
            minDist = (player.position - f.position):length(),
            startPos = f.position,
            minZ = f.position.z,
        }
        ragdoll.setCombatTarget(f, player)
    end

    while core.getSimulationTime() - start < duration do
        local now = core.getSimulationTime()
        local elapsed = now - start
        if now - refresh >= 2.0 then
            refresh = now
            player:sendEvent('awningFatigue', {})
            if hp(player) < 5000 then player:sendEvent('awningHealth', { value = 20000 }) end
            for _, f in ipairs(foes) do
                if f:isValid() then
                    ragdoll.setCombatTarget(f, player)
                    if not isCreature then f:sendEvent('duelistFatigue', { ratio = 1.0 }) end
                end
            end
        end
        if opts.onTick then opts.onTick(elapsed, now) end

        local curHp = hp(player)
        local hpDrop = curHp < prevHp - 0.1
        if hpDrop then
            totalHpHits = totalHpHits + 1
            prevHp = curHp
        end

        local pPos = player.position
        for i, f in ipairs(foes) do
            if f:isValid() then
                local tr = tracks[i]
                local fPos = f.position
                local d3 = (pPos - fPos):length()
                tr.minDist = math.min(tr.minDist, d3)
                tr.minZ = math.min(tr.minZ, fPos.z)
                local mode = ''
                if not isCreature then
                    local st = ragdoll.getState(f)
                    mode = st and st.controller and st.controller.mode or ''
                    local sr = st and st.strikeResults or {}
                    local stage = st and st.attackStage or ''
                    if not tr.firstAtk and ((sr.attacks or 0) > tr.atk0 or stage == 'wind' or stage == 'cut') then
                        tr.firstAtk = elapsed
                    end
                else
                    if hpDrop then
                        tr.hpHits = tr.hpHits + 1
                        if not tr.firstAtk then tr.firstAtk = elapsed end
                    end
                end

                local down = (mode == 'falling' or mode == 'fallen' or mode == 'getting_up' or mode == 'blend_back')
                if not down and d3 > reachDist then
                    local moved = util.vector3(fPos.x - tr.anchor.x, fPos.y - tr.anchor.y, fPos.z - tr.anchor.z):length()
                    if moved >= 12 then
                        tr.anchor, tr.stillSince = fPos, now
                    else
                        tr.maxStillFar = math.max(tr.maxStillFar, now - tr.stillSince)
                    end
                else
                    tr.anchor, tr.stillSince = fPos, now
                end
            end
        end
        coroutine.yield()
    end

    local pPos = player.position
    for i, f in ipairs(foes) do
        local tr = tracks[i]
        local st = not isCreature and ragdoll.getState(f) or nil
        local sr = st and st.strikeResults or {}
        local attacks = not isCreature and ((sr.attacks or 0) - tr.atk0) or tr.hpHits
        local touched = not isCreature and ((sr.touched or 0) - tr.touch0) or tr.hpHits
        local endDist = f:isValid() and (pPos - f.position):length() or -1
        local endZ = f:isValid() and f.position.z or -9999
        local trapped = (endDist > 130) or (tr.maxStillFar > 3.0) or (endZ < -180)
        print(string.format('%s_SUMMARY foe=%d id=%s lvl=%s first_atk_s=%.2f attacks=%d touched=%d hp_hits=%d max_still_far=%.2f min_dist=%.0f end_dist=%.0f start_z=%.1f end_z=%.1f min_z=%.1f trapped=%s',
            opts.label, i, f.recordId, tostring(opts.level or 'crea'),
            tr.firstAtk or -1.0, attacks, touched, isCreature and tr.hpHits or totalHpHits,
            tr.maxStillFar, tr.minDist, endDist, tr.startPos.z, endZ, tr.minZ, tostring(trapped)))
    end
end

for _, lvl in ipairs({ 12, 35 }) do
    testing.registerGlobalTest(string.format('PURSUIT-LEDGE-%d jump down 110u ledge', lvl), function()
        local cell = 'OpenMW Ragdoll Test Floor'
        local player = setupPursuitPlayer(cell, util.vector3(600, -1100, 0), math.pi)
        local deck, center, half, topZ = spawnSizedCrate(cell, util.vector3(600, -1400, 0), 760, 110)
        local footY = center.y - half.y
        player:teleport(cell, util.vector3(center.x, footY + 28, topZ + 12),
            { onGround = true, rotation = util.transform.rotateZ(math.pi) })
        local foe = spawnPursuitNpc(cell, util.vector3(center.x, footY + 300, topZ + 12), math.pi,
            string.format('PURSUIT-LEDGE-%d foe', lvl), lvl)
        wait(0.3)
        foe:sendEvent('duelDuelistConfigure', pursuitRanks[lvl])
        wait(0.8)
        ragdoll.setPowered(player, true)
        ragdoll.setPowered(foe, true)
        wait(0.8)
        ragdoll.setCombatTarget(foe, player)

        -- Player jumps down off the 110 u ledge and stops 70 u from its foot, facing north.
        local waitY = footY - 70
        local j0 = core.getSimulationTime()
        while core.getSimulationTime() - j0 < 3.5 do
            local p = player.position
            if p.z < 20 and p.y <= waitY + 12 then break end
            local doJump = p.z > 60 and p.y <= footY + 45
            player:sendEvent('touchWalk', { value = 1, side = 0, run = true, jump = doJump, yawRate = 0 })
            coroutine.yield()
        end
        player:sendEvent('touchWalk', { value = 0, side = 0, run = false, jump = false, yawRate = false })
        if player.position.z > 25 or math.abs(player.position.y - waitY) > 45 then
            ragdoll.setPowered(player, false)
            wait(0.1)
            player:teleport(cell, util.vector3(center.x, waitY, 2), { onGround = true, rotation = util.transform.rotateZ(0) })
            wait(0.3)
            ragdoll.setPowered(player, true)
            wait(0.5)
        else
            local tTurn = core.getSimulationTime()
            while core.getSimulationTime() - tTurn < 0.5 do
                local err = wrapAngle(0 - player.rotation:getYaw())
                player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = clamp(err * 10, -10, 10) })
                if math.abs(err) < 0.08 then break end
                coroutine.yield()
            end
            player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
        end
        print(string.format('PURSUIT-LEDGE-%d_SETUP top_z=%.1f foot_y=%.1f player=%.1f,%.1f,%.1f foe=%.1f,%.1f,%.1f',
            lvl, topZ, footY, player.position.x, player.position.y, player.position.z,
            foe.position.x, foe.position.y, foe.position.z))

        runPursuitMonitor({ label = 'PURSUIT-LEDGE-' .. lvl, level = lvl, foes = { foe }, duration = 25.0 })

        ragdoll.setPowered(foe, false)
        foe:remove()
        if deck and deck:isValid() then deck:remove() end
        ragdoll.setPowered(player, false)
        wait(0.3)
    end)

    testing.registerGlobalTest(string.format('PURSUIT-STAIR-%d steep Balmora outdoor stair', lvl), function()
        local player = setupPursuitPlayer('', util.vector3(-23440, -10550, 750), -math.pi / 2)
        local foe = spawnPursuitNpc('', util.vector3(-24030, -10550, 1000), math.pi / 2,
            string.format('PURSUIT-STAIR-%d foe', lvl), lvl)
        wait(0.3)
        foe:sendEvent('duelDuelistConfigure', pursuitRanks[lvl])
        wait(0.8)
        ragdoll.setPowered(player, true)
        ragdoll.setPowered(foe, true)
        wait(0.8)
        print(string.format('PURSUIT-STAIR-%d_SETUP player=%.1f,%.1f,%.1f foe=%.1f,%.1f,%.1f',
            lvl, player.position.x, player.position.y, player.position.z,
            foe.position.x, foe.position.y, foe.position.z))

        runPursuitMonitor({ label = 'PURSUIT-STAIR-' .. lvl, level = lvl, foes = { foe }, duration = 25.0 })

        ragdoll.setPowered(foe, false)
        foe:remove()
        ragdoll.setPowered(player, false)
        wait(0.3)
    end)

    testing.registerGlobalTest(string.format('PURSUIT-WATER-%d Odai knee-deep water', lvl), function()
        local player = setupPursuitPlayer('', util.vector3(-19420, -17800, 30), -math.pi / 2)
        local foe = spawnPursuitNpc('', util.vector3(-19820, -17800, 160), math.pi / 2,
            string.format('PURSUIT-WATER-%d foe', lvl), lvl)
        wait(0.3)
        foe:sendEvent('duelDuelistConfigure', pursuitRanks[lvl])
        wait(0.8)
        ragdoll.setPowered(player, true)
        ragdoll.setPowered(foe, true)
        wait(0.8)
        print(string.format('PURSUIT-WATER-%d_SETUP player=%.1f,%.1f,%.1f foe=%.1f,%.1f,%.1f',
            lvl, player.position.x, player.position.y, player.position.z,
            foe.position.x, foe.position.y, foe.position.z))

        runPursuitMonitor({ label = 'PURSUIT-WATER-' .. lvl, level = lvl, foes = { foe }, duration = 25.0 })

        ragdoll.setPowered(foe, false)
        foe:remove()
        ragdoll.setPowered(player, false)
        wait(0.3)
    end)

    testing.registerGlobalTest(string.format('PURSUIT-ROCK-%d three enemies onto 40u crate', lvl), function()
        local cell = 'OpenMW Ragdoll Test Floor'
        local player = setupPursuitPlayer(cell, util.vector3(600, -1400, 0), 0)
        local rock, center, _, topZ = spawnSizedCrate(cell, util.vector3(600, -1400, 0), 72, 40)
        player:teleport(cell, util.vector3(center.x, center.y, topZ + 4),
            { onGround = true, rotation = util.transform.rotateZ(0) })
        wait(0.3)
        local starts = {
            util.vector3(510, -1080, 0),
            util.vector3(600, -1060, 0),
            util.vector3(690, -1080, 0),
        }
        local foes = {}
        for i, sp in ipairs(starts) do
            foes[i] = spawnPursuitNpc(cell, sp, math.pi, string.format('PURSUIT-ROCK-%d foe %d', lvl, i), lvl)
        end
        wait(0.3)
        for _, f in ipairs(foes) do f:sendEvent('duelDuelistConfigure', pursuitRanks[lvl]) end
        wait(0.8)
        ragdoll.setPowered(player, true)
        for _, f in ipairs(foes) do ragdoll.setPowered(f, true) end
        wait(0.8)
        for _, f in ipairs(foes) do ragdoll.setCombatTarget(f, player) end
        print(string.format('PURSUIT-ROCK-%d_SETUP top_z=%.1f player=%.1f,%.1f,%.1f foes=%d',
            lvl, topZ, player.position.x, player.position.y, player.position.z, #foes))

        runPursuitMonitor({ label = 'PURSUIT-ROCK-' .. lvl, level = lvl, foes = foes, duration = 25.0 })

        for _, f in ipairs(foes) do
            ragdoll.setPowered(f, false)
            f:remove()
        end
        if rock and rock:isValid() then rock:remove() end
        ragdoll.setPowered(player, false)
        wait(0.3)
    end)
end

testing.registerGlobalTest('PURSUIT-CREA-WATER mudcrab and slaughterfish in knee-deep Odai', function()
    local player = setupPursuitPlayer('', util.vector3(-19400, -17800, 30), -math.pi / 2)
    ragdoll.setPowered(player, true)
    wait(0.8)

    local specs = {
        { label = 'PURSUIT-CREA-MUDCRAB', id = 'mudcrab', pos = util.vector3(-19640, -17800, 60), onGround = true, yaw = math.pi / 2 },
        { label = 'PURSUIT-CREA-SLAUGHTERFISH', id = 'slaughterfish', pos = util.vector3(-19140, -17800, -45), onGround = false, yaw = -math.pi / 2 },
    }
    for _, sp in ipairs(specs) do
        local crea = world.createObject(sp.id, 1)
        crea:teleport('', sp.pos, { onGround = sp.onGround, rotation = util.transform.rotateZ(sp.yaw) })
        crea:addScript('duelist.lua')
        wait(0.3)
        crea:sendEvent('duelDuelistConfigure', { health = 5000, fight = 100 })
        wait(0.4)
        print(string.format('%s_SETUP player=%.1f,%.1f,%.1f crea=%.1f,%.1f,%.1f',
            sp.label, player.position.x, player.position.y, player.position.z,
            crea.position.x, crea.position.y, crea.position.z))
        runPursuitMonitor({
            label = sp.label, level = 'crea', foes = { crea }, duration = 25.0,
            isCreature = true, reachDist = 95.0,
        })
        crea:remove()
        wait(0.4)
    end
    ragdoll.setPowered(player, false)
    wait(0.3)
end)

-- Correction 2 proof: enemy with its back 40 u from a solid wall on flat ground
-- vs the exact same fight in the open (25 s each). mCornered must never turn true
-- against a wall, and attack counts must stay within 2 of the open fight.
local function runWallBackFight(lvl, withWall)
    local types = require('openmw.types')
    local cell = 'OpenMW Ragdoll Test Floor'
    local foeStart = util.vector3(600, -1400, 0)
    local playerStart = util.vector3(600, -1482, 0)
    local player = setupPursuitPlayer(cell, playerStart, 0)
    if not types.Actor.inventory(player):find('iron dagger') then
        world.createObject('iron dagger', 1):moveInto(types.Actor.inventory(player))
    end
    wait(0.2)
    player:sendEvent('threatArm', { weapon = 'iron dagger', skills = { shortblade = 50, longblade = 50 } })

    local wall
    local wallGap = -1
    if withWall then
        wall = world.createObject('crate_01_empty', 1)
        wall:teleport(cell, util.vector3(600, -1200, 120))
        coroutine.yield()
        local bb0 = wall:getBoundingBox()
        local h0 = math.max(1, bb0.halfSize.z * 2)
        wall:setScale(220.0 / h0)
        coroutine.yield()
        local bb1 = wall:getBoundingBox()
        local dz = 0.0 - (bb1.center.z - bb1.halfSize.z)
        local dy = -1360.0 - (bb1.center.y - bb1.halfSize.y)
        wall:teleport(cell, util.vector3(600, wall.position.y + dy, wall.position.z + dz))
        coroutine.yield()
        local bb = wall:getBoundingBox()
        wallGap = (bb.center.y - bb.halfSize.y) - foeStart.y
        print(string.format('WALL-BACK-%d_WALL south_y=%.1f bottom_z=%.1f top_z=%.1f width=%.1f gap=%.1f',
            lvl, bb.center.y - bb.halfSize.y, bb.center.z - bb.halfSize.z,
            bb.center.z + bb.halfSize.z, bb.halfSize.x * 2, wallGap))
    end

    local foe = spawnPursuitNpc(cell, foeStart, math.pi,
        string.format('WALL-BACK-%d %s', lvl, withWall and 'wall' or 'open'), lvl)
    wait(0.3)
    local cfg = {}
    for k, v in pairs(pursuitRanks[lvl]) do cfg[k] = v end
    if lvl == 12 then
        cfg.agility, cfg.speed, cfg.acrobatics = 90, 85, 85
    end
    foe:sendEvent('duelDuelistConfigure', cfg)
    wait(0.8)
    ragdoll.setPowered(player, true)
    ragdoll.setPowered(foe, true)
    wait(0.8)
    ragdoll.setCombatTarget(foe, player)
    ragdoll.prepareMouseInput()

    local held = false
    local function cutDown()
        if not held then ragdoll.injectMouseInput(0, 0, true, 1); held = true end
    end
    local function cutUp()
        if held then ragdoll.injectMouseInput(0, 0, false, 1); held = false end
    end

    local duration = 25.0
    local start = core.getSimulationTime()
    local nextCut, cutEnd, refresh = start + 0.6, nil, start
    local foeAnchor, stillSince, maxStill = foe.position, start, 0
    local st0 = ragdoll.getState(foe)
    local atk0 = (st0 and st0.strikeResults and st0.strikeResults.attacks) or 0
    local touch0 = (st0 and st0.strikeResults and st0.strikeResults.touched) or 0

    while core.getSimulationTime() - start < duration do
        local now = core.getSimulationTime()
        if now - refresh >= 2.0 then
            refresh = now
            ragdoll.setCombatTarget(foe, player)
            player:sendEvent('awningFatigue', {})
            foe:sendEvent('duelistFatigue', { ratio = 0.95 })
        end
        local diff = foe.position - player.position
        local dist = math.sqrt(diff.x ^ 2 + diff.y ^ 2)
        local bearing = math.atan2(diff.x, diff.y)
        local yawErr = wrapAngle(bearing - player.rotation:getYaw())
        local yawRate = clamp(yawErr * 10, -10, 10)
        local moveFwd = 0
        if math.abs(yawErr) < 0.6 then
            if dist > 84 then moveFwd = 0.55
            elseif dist < 50 then moveFwd = -0.30 end
        end
        player:sendEvent('touchWalk', { value = moveFwd, side = 0, run = false, yawRate = yawRate })

        if not held and now >= nextCut and dist <= 135 and math.abs(yawErr) < 0.65 then
            cutDown()
            ragdoll.injectMouseInput(160, 0, true, 1)
            cutEnd = now + 0.34
        end
        if held and cutEnd and now >= cutEnd then
            ragdoll.injectMouseInput(-180, 0, true, 1)
            cutUp()
            nextCut = now + 1.0
            cutEnd = nil
        end

        local fpos = foe.position
        local moved = util.vector3(fpos.x - foeAnchor.x, fpos.y - foeAnchor.y, 0):length()
        if moved >= 10 then
            foeAnchor, stillSince = fpos, now
        else
            maxStill = math.max(maxStill, now - stillSince)
        end
        coroutine.yield()
    end
    cutUp()
    player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
    local st1 = ragdoll.getState(foe)
    local sr1 = st1 and st1.strikeResults or {}
    local attacks = (sr1.attacks or 0) - atk0
    local touched = (sr1.touched or 0) - touch0
    print(string.format('WALL-BACK-%d_SUMMARY mode=%s lvl=%d attacks=%d touched=%d max_still=%.2f wall_gap=%.1f',
        lvl, withWall and 'wall' or 'open', lvl, attacks, touched, maxStill, wallGap))

    ragdoll.setPowered(foe, false)
    foe:remove()
    if wall and wall:isValid() then wall:remove() end
    ragdoll.setPowered(player, false)
    wait(0.3)
end

for _, lvl in ipairs({ 12, 35 }) do
    testing.registerGlobalTest(string.format('WALL-BACK-%d back 40u from wall vs open 25s', lvl), function()
        runWallBackFight(lvl, true)
        runWallBackFight(lvl, false)
    end)
end

-- Correction 4 proof: player on top of a 160 u high block with no way up, enemy below.
-- Direct chase must give up within 2 s and let vanilla no-path flight decide,
-- never running against the block for more than 3 s.
testing.registerGlobalTest('CHASE-BLOCK-01 enemy gives up against 160u block', function()
    local cell = 'OpenMW Ragdoll Test Floor'
    local player = setupPursuitPlayer(cell, util.vector3(600, -1100, 0), 0)
    local block = world.createObject('crate_01_empty', 1)
    block:teleport(cell, util.vector3(600, -1400, 80))
    coroutine.yield()
    local bb0 = block:getBoundingBox()
    local h0 = math.max(1, bb0.halfSize.z * 2)
    block:setScale(160.0 / h0)
    coroutine.yield()
    local bb1 = block:getBoundingBox()
    local dz = 0.0 - (bb1.center.z - bb1.halfSize.z)
    block:teleport(cell, util.vector3(600, -1400, block.position.z + dz))
    coroutine.yield()
    local bb = block:getBoundingBox()
    local center, half, topZ = bb.center, bb.halfSize, bb.center.z + bb.halfSize.z
    print(string.format('CHASE-BLOCK-01_BLOCK center=%.1f,%.1f,%.1f size=%.1fx%.1fx%.1f bottom_z=%.1f top_z=%.1f',
        center.x, center.y, center.z, half.x * 2, half.y * 2, half.z * 2, bb.center.z - half.z, topZ))

    player:teleport(cell, util.vector3(center.x, center.y + half.y - 20, topZ + 4),
        { onGround = true, rotation = util.transform.rotateZ(0) })
    wait(0.8)
    ragdoll.setPowered(player, true)
    wait(0.6)

    for _, spec in ipairs({
        { label = 'far', lvl = 12, startOffset = 180 },
        { label = 'near', lvl = 35, startOffset = 45 },
    }) do
        local foe = spawnPursuitNpc(cell, util.vector3(center.x, center.y + half.y + spec.startOffset, 0), math.pi,
            'CHASE-BLOCK-01 ' .. spec.label, spec.lvl)
        wait(0.3)
        foe:sendEvent('duelDuelistConfigure', pursuitRanks[spec.lvl])
        wait(0.8)
        ragdoll.setPowered(foe, true)
        wait(0.6)
        ragdoll.setCombatTarget(foe, player)

        local start = core.getSimulationTime()
        local prevT = start
        local nextTick = start
        local curAgainst, maxAgainst, totalAgainst = 0, 0, 0
        local curNear, maxNear = 0, 0
        local minEdge = 1e9
        while core.getSimulationTime() - start < 15.0 do
            local now = core.getSimulationTime()
            local dt = now - prevT
            prevT = now
            local fpos = foe.position
            local dx = math.max(0, math.abs(fpos.x - center.x) - half.x)
            local dy = math.max(0, math.abs(fpos.y - center.y) - half.y)
            local edgeDist = math.sqrt(dx * dx + dy * dy)
            minEdge = math.min(minEdge, edgeDist)
            local toBlock = util.vector3(center.x - fpos.x, center.y - fpos.y, 0)
            local yaw = foe.rotation:getYaw()
            local fwd = util.vector3(math.sin(yaw), math.cos(yaw), 0)
            local facing = toBlock:length() > 1 and (toBlock:normalize() * fwd) or 0
            local against = (edgeDist < 42) and (facing > 0.35)
            local nearFacing = (edgeDist < 55) and (facing > 0.35)
            if against then
                curAgainst = curAgainst + dt
                totalAgainst = totalAgainst + dt
                maxAgainst = math.max(maxAgainst, curAgainst)
            else
                curAgainst = 0
            end
            if nearFacing then
                curNear = curNear + dt
                maxNear = math.max(maxNear, curNear)
            else
                curNear = 0
            end
            if now >= nextTick then
                nextTick = now + 1.0
                print(string.format('CHASE-BLOCK-01_TICK case=%s t=%.1f pos=%.1f,%.1f,%.1f edge=%.1f facing=%.2f against=%.2f',
                    spec.label, now - start, fpos.x, fpos.y, fpos.z, edgeDist, facing, curAgainst))
            end
            coroutine.yield()
        end
        local fpos = foe.position
        local dx = math.max(0, math.abs(fpos.x - center.x) - half.x)
        local dy = math.max(0, math.abs(fpos.y - center.y) - half.y)
        local endEdge = math.sqrt(dx * dx + dy * dy)
        print(string.format('CHASE-BLOCK-01_SUMMARY case=%s lvl=%d max_against_s=%.2f total_against_s=%.2f max_near_s=%.2f min_edge=%.1f end_edge=%.1f end_z=%.1f',
            spec.label, spec.lvl, maxAgainst, totalAgainst, maxNear, minEdge, endEdge, fpos.z))
        ragdoll.setPowered(foe, false)
        foe:remove()
        wait(0.3)
    end
    if block and block:isValid() then block:remove() end
    ragdoll.setPowered(player, false)
    wait(0.3)
end)

local mqPathData, mqStateData

local function mqFindAny(cell, recordId)
    local want = recordId:lower()
    for _, obj in ipairs(cell:getAll()) do
        if obj.recordId:lower() == want then return obj end
    end
    return nil
end

local function mqFindAll(cell, recordId)
    local want = recordId:lower()
    local out = {}
    for _, obj in ipairs(cell:getAll()) do
        if obj.recordId:lower() == want then out[#out + 1] = obj end
    end
    return out
end

local function mqActorInfo(obj)
    local types = require('openmw.types')
    if not obj or not obj:isValid() then return 'invalid' end
    local rec = obj.type.record(obj)
    local hp = types.Actor.stats.dynamic.health(obj)
    local inv = {}
    if types.Actor.objectIsInstance(obj) then
        for _, item in ipairs(types.Actor.inventory(obj):getAll()) do
            inv[#inv + 1] = item.recordId .. 'x' .. tostring(item.count)
        end
    end
    local p = obj.position
    return string.format('id=%s type=%s persistent=%s hp=%.0f/%.0f dead=%s en=%s pos=%.1f,%.1f,%.1f sc=[%s] inv=[%s]',
        obj.recordId, tostring(obj.type), tostring(rec and rec.isPersistent),
        hp.current, hp.base, tostring(types.Actor.isDead(obj)), tostring(obj.enabled),
        p.x, p.y, p.z, dumpScriptVars(obj), table.concat(inv, ','))
end

testing.registerGlobalTest('MQ-PROBE inspect all main quest gate cells', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)

    -- Gate 1: Vemynal, Hall of Torque
    local c1 = world.getCellByName("Vemynal, Hall of Torque")
    if c1 then
        local v = mqFindAny(c1, 'dagoth vemyn')
        print('MQP_G1_VEMYN ' .. mqActorInfo(v))
        for _, obj in ipairs(c1:getAll()) do
            if types.Actor.objectIsInstance(obj) and obj.id ~= player.id then
                print('MQP_G1_ACTOR ' .. obj.recordId .. ' pos=' .. string.format('%.0f,%.0f,%.0f', obj.position.x, obj.position.y, obj.position.z))
            end
        end
    end

    -- Gate 2: Odrosal, Dwemer Training Academy & Odrosal, Tower
    for _, cname in ipairs({ "Odrosal, Dwemer Training Academy", "Odrosal, Tower" }) do
        local c = world.getCellByName(cname)
        if c then
            for _, obj in ipairs(c:getAll()) do
                if types.Actor.objectIsInstance(obj) and obj.id ~= player.id then
                    print('MQP_G2_ACTOR cell=[' .. cname .. '] ' .. mqActorInfo(obj))
                elseif obj.recordId:lower() == 'keening' then
                    local p = obj.position
                    print(string.format('MQP_G2_KEENING cell=[%s] pos=%.1f,%.1f,%.1f en=%s sc=[%s]',
                        cname, p.x, p.y, p.z, tostring(obj.enabled), dumpScriptVars(obj)))
                elseif types.Door.objectIsInstance(obj) and types.Door.isTeleport(obj) then
                    local d = types.Door.destCell(obj)
                    local p = obj.position
                    print(string.format('MQP_G2_DOOR cell=[%s] id=%s pos=%.0f,%.0f,%.0f -> [%s]',
                        cname, obj.recordId, p.x, p.y, p.z, d and d.name or 'ext'))
                end
            end
        end
    end

    -- Gate 3: Ilunibi, Soul's Rattle
    local c3 = world.getCellByName("Ilunibi, Soul's Rattle")
    if c3 then
        for _, obj in ipairs(c3:getAll()) do
            if types.Actor.objectIsInstance(obj) and obj.id ~= player.id then
                print('MQP_G3_ACTOR ' .. mqActorInfo(obj))
            end
        end
    end

    -- Gate 4: Bolvyn Venim & Vivec, Arena Pit
    local c4a = world.getCellByName("Ald-ruhn, Venim Manor Private Quarters")
    if c4a then
        local bv = mqFindAny(c4a, 'bolvyn venim')
        print('MQP_G4_VENIM ' .. mqActorInfo(bv))
    end
    local c4b = world.getCellByName("Vivec, Arena Pit")
    if c4b then
        for _, obj in ipairs(c4b:getAll()) do
            if types.Actor.objectIsInstance(obj) and obj.id ~= player.id then
                print('MQP_G4_ARENA_ACTOR ' .. mqActorInfo(obj))
            elseif types.Door.objectIsInstance(obj) and types.Door.isTeleport(obj) then
                local d = types.Door.destCell(obj)
                local dp = types.Door.destPosition(obj)
                print(string.format('MQP_G4_ARENA_DOOR id=%s pos=%.0f,%.0f,%.0f -> [%s] dest=%.0f,%.0f,%.0f',
                    obj.recordId, obj.position.x, obj.position.y, obj.position.z,
                    d and d.name or 'ext', dp.x, dp.y, dp.z))
            end
        end
    end

    -- Gate 5: Vivec, Black Shalk Cornerclub -> Lower Waistworks -> Jobasha's Rare Books
    for _, cname in ipairs({
        "Vivec, Black Shalk Cornerclub",
        "Vivec, Foreign Quarter Lower Waistworks",
        "Vivec, Jobasha's Rare Books",
    }) do
        local c = world.getCellByName(cname)
        if c then
            for _, obj in ipairs(c:getAll()) do
                if types.Actor.objectIsInstance(obj) and obj.id ~= player.id then
                    if cname ~= "Vivec, Foreign Quarter Lower Waistworks" then
                        print('MQP_G5_ACTOR cell=[' .. cname .. '] ' .. mqActorInfo(obj))
                    end
                elseif types.Door.objectIsInstance(obj) and types.Door.isTeleport(obj) then
                    local d = types.Door.destCell(obj)
                    local dp = types.Door.destPosition(obj)
                    print(string.format('MQP_G5_DOOR cell=[%s] id=%s pos=%.0f,%.0f,%.0f -> [%s] dest=%.0f,%.0f,%.0f',
                        cname, obj.recordId, obj.position.x, obj.position.y, obj.position.z,
                        d and d.name or 'ext', dp.x, dp.y, dp.z))
                end
            end
        end
    end

    -- Also check Odrosal Tower after entering it (for leveled creatures), and local scripts for Gares/Venim/Huleeya/Ulath-Pal
    player:teleport("Odrosal, Tower", util.vector3(150, 150, 144), { onGround = true })
    wait(0.6)
    for _, obj in ipairs(player.cell:getAll()) do
        if types.Actor.objectIsInstance(obj) and obj.id ~= player.id then
            print('MQP_G2_TOWER_LIVE ' .. mqActorInfo(obj))
        elseif obj.recordId:lower() == 'keening' then
            print(string.format('MQP_G2_TOWER_KEENING pos=%.1f,%.1f,%.1f sc=[%s]',
                obj.position.x, obj.position.y, obj.position.z, dumpScriptVars(obj)))
        end
    end
    player:teleport("Ilunibi, Soul's Rattle", util.vector3(4159, 4600, 12224), { onGround = true })
    wait(0.4)
    print('MQP_G3_GARES_LIVE ' .. mqActorInfo(mqFindAny(player.cell, 'dagoth gares')))

    player:teleport("Ald-ruhn, Venim Manor Private Quarters", util.vector3(-900, -498, 10), { onGround = true })
    wait(0.4)
    print('MQP_G4_VENIM_LIVE ' .. mqActorInfo(mqFindAny(player.cell, 'bolvyn venim')))

    player:teleport("Vivec, Black Shalk Cornerclub", util.vector3(550, -346, -48), { onGround = true })
    wait(0.4)
    print('MQP_G5_HULEEYA_LIVE ' .. mqActorInfo(mqFindAny(player.cell, 'huleeya')))
    for _, obj in ipairs(player.cell:getAll(types.NPC)) do
        if obj.id ~= player.id then
            local sc = world.mwscript.getLocalScript(obj, player)
            if sc then print('MQP_G5_CC_SC id=' .. obj.recordId .. ' sc=[' .. dumpScriptVars(obj) .. ']') end
        end
    end

    -- Gate 6: Arkngthand exterior crank + Hall of Centrifuge + Cells of Hollow Hand
    player:teleport('', util.vector3(3184, -14484, 3600), { onGround = true })
    wait(0.8)
    local extCell = player.cell
    local crankPos = util.vector3(3184, -14484, 3564)
    for _, obj in ipairs(extCell:getAll()) do
        local dist = (obj.position - crankPos):length()
        if dist < 1800 then
            local rid = obj.recordId:lower()
            if rid:find('crank') or rid:find('door') or rid:find('arkn') or rid:find('bar') or types.Door.objectIsInstance(obj) or types.Activator.objectIsInstance(obj) then
                local destStr = ''
                if types.Door.objectIsInstance(obj) and types.Door.isTeleport(obj) then
                    local dc = types.Door.destCell(obj)
                    local dp = types.Door.destPosition(obj)
                    destStr = string.format(' -> [%s] %.0f,%.0f,%.0f', dc and dc.name or 'ext', dp.x, dp.y, dp.z)
                end
                print(string.format('MQP_G6_EXT id=%s type=%s dist=%.0f pos=%.1f,%.1f,%.1f en=%s sc=[%s]%s',
                    obj.recordId, tostring(obj.type), dist, obj.position.x, obj.position.y, obj.position.z,
                    tostring(obj.enabled), dumpScriptVars(obj), destStr))
            end
        end
    end
    for _, cname in ipairs({ "Arkngthand, Hall of Centrifuge", "Arkngthand, Cells of Hollow Hand" }) do
        local c = world.getCellByName(cname)
        if c then
            for _, obj in ipairs(c:getAll()) do
                local rid = obj.recordId:lower()
                if types.Actor.objectIsInstance(obj) and obj.id ~= player.id then
                    print('MQP_G6_ACTOR cell=[' .. cname .. '] ' .. mqActorInfo(obj))
                elseif rid:find('cube') or rid:find('artifact60') or rid:find('puzzle') then
                    print(string.format('MQP_G6_ITEM cell=[%s] id=%s pos=%.1f,%.1f,%.1f sc=[%s]',
                        cname, obj.recordId, obj.position.x, obj.position.y, obj.position.z, dumpScriptVars(obj)))
                elseif types.Door.objectIsInstance(obj) and types.Door.isTeleport(obj) then
                    local dc = types.Door.destCell(obj)
                    local dp = types.Door.destPosition(obj)
                    print(string.format('MQP_G6_DOOR cell=[%s] id=%s pos=%.0f,%.0f,%.0f -> [%s] dest=%.0f,%.0f,%.0f',
                        cname, obj.recordId, obj.position.x, obj.position.y, obj.position.z,
                        dc and dc.name or 'ext', dp.x, dp.y, dp.z))
                end
            end
        end
    end
    print('MQP_G6_RECS cube00=' .. tostring(types.Miscellaneous.records['misc_dwrv_ark_cube00'] ~= nil)
        .. ' artifact60=' .. tostring(types.Miscellaneous.records['misc_dwrv_artifact60'] ~= nil))

    -- Gate 7: Erabenimsun Camp, Ashkhan's Yurt
    local c7 = world.getCellByName("Erabenimsun Camp, Ashkhan's Yurt")
    if c7 then
        for _, obj in ipairs(c7:getAll()) do
            if types.Actor.objectIsInstance(obj) and obj.id ~= player.id then
                print('MQP_G7_ACTOR ' .. mqActorInfo(obj))
            end
        end
    end
end)

local function mqWait(seconds, each)
    local start = core.getSimulationTime()
    local realStart = core.getRealTime()
    local realCap = math.max(15.0, seconds * 5.0 + 15.0)
    while core.getSimulationTime() - start < seconds do
        if core.getRealTime() - realStart > realCap then
            print(string.format('MQ_WAIT_REALCAP want=%.1f got=%.2f real=%.1f',
                seconds, core.getSimulationTime() - start, core.getRealTime() - realStart))
            break
        end
        if each then each() end
        coroutine.yield()
    end
end

local function mqCheckPlayerState(player)
    mqStateData = nil
    player:sendEvent('mqCheckState')
    local deadline = core.getRealTime() + 5.0
    while not mqStateData and core.getRealTime() < deadline do
        coroutine.yield()
    end
    return mqStateData
end

local function mqQuestStage(player, qid)
    local types = require('openmw.types')
    local q = types.Player.quests(player)[qid:lower()]
    return q and q.stage or 0
end

local function mqHasSpellOrActive(state, needle)
    if not state then return false, '' end
    local low = needle:lower()
    local hits = {}
    for _, s in ipairs(state.spells or {}) do
        if s:lower():find(low, 1, true) then hits[#hits + 1] = 'spell:' .. s end
    end
    for _, s in ipairs(state.activeSpells or {}) do
        if s:lower():find(low, 1, true) then hits[#hits + 1] = 'active:' .. s end
    end
    return #hits > 0, table.concat(hits, ',')
end

-- Real melee combat helper: walks into range, faces enemy, delivers real mouse-drag strokes,
-- tracks strokes, hits landed, cumulative player damage (even with HP top-ups), and player falls with/without a blow.
local function mqFightTarget(opts)
    local types = require('openmw.types')
    local player = world.players[1]
    local target = opts.target
    local label = opts.label
    local hp = function(a) return types.Actor.stats.dynamic.health(a).current end
    local hpCap = opts.playerHpCap or 5000

    local dragCycles = {
        { 1800, 0, -3000, 0 },
        { -1800, 0, 3000, 0 },
        { 0, -1800, 0, 3000 },
    }

    local strokes, hitsLanded, totalTargetDmg = 0, 0, 0
    local playerDmgTotal = 0
    local prevPlayerHp = hp(player)
    local fallsTotal, fallsNoBlow = 0, 0
    local prevMode = ''
    local lastBlowT = nil
    local startT = core.getSimulationTime()
    local prevEnemyTouches = 0
    do
        local es = ragdoll.getState(target)
        local er = es and es.strikeResults
        if er then prevEnemyTouches = (er.touched or 0) + (er.guarded or 0) end
    end

    local function samplePlayer()
        local now = core.getSimulationTime()
        local curHp = hp(player)
        if curHp < prevPlayerHp - 0.1 then
            playerDmgTotal = playerDmgTotal + (prevPlayerHp - curHp)
            lastBlowT = now
        end
        prevPlayerHp = curHp
        if target:isValid() then
            local es = ragdoll.getState(target)
            local er = es and es.strikeResults
            if er then
                local touches = (er.touched or 0) + (er.guarded or 0)
                if touches > prevEnemyTouches then
                    lastBlowT = now
                    prevEnemyTouches = touches
                end
            end
        end
        local ps = ragdoll.getState(player)
        local mode = ps and ps.controller and ps.controller.mode or ''
        local isDown = (mode == 'falling' or mode == 'fallen')
        local wasDown = (prevMode == 'falling' or prevMode == 'fallen')
        if isDown and not wasDown then
            fallsTotal = fallsTotal + 1
            local dtBlow = lastBlowT and (now - lastBlowT) or 999
            local noBlow = dtBlow > 1.5
            if noBlow then fallsNoBlow = fallsNoBlow + 1 end
            print(string.format('%s_PLAYER_FALL n=%d t=%.2f mode=%s dt_blow=%.2f no_blow=%s pos=%.1f,%.1f,%.1f',
                label, fallsTotal, now - startT, mode, dtBlow, tostring(noBlow),
                player.position.x, player.position.y, player.position.z))
        end
        prevMode = mode
        if curHp < hpCap * 0.4 then
            player:sendEvent('awningHealth', { value = hpCap })
            prevPlayerHp = hpCap
        end
    end

    local function isDone()
        if not target:isValid() or not target.enabled then return true end
        if types.Actor.isDead(target) then return true end
        return false
    end

    local function closeIn(wantDist, maxSec)
        local t0 = core.getSimulationTime()
        local rt0 = core.getRealTime()
        while core.getSimulationTime() - t0 < (maxSec or 3.5) and core.getRealTime() - rt0 < 15.0 do
            samplePlayer()
            if isDone() then break end
            local diff = target.position - player.position
            local d2 = math.sqrt(diff.x ^ 2 + diff.y ^ 2)
            local bear = math.atan2(diff.x, diff.y)
            local err = wrapAngle(bear - player.rotation:getYaw())
            if d2 <= wantDist then
                player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = clamp(err * 12, -12, 12) })
                if math.abs(err) < 0.15 then break end
            else
                player:sendEvent('touchWalk', { value = 1, side = 0, run = d2 > 140, yawRate = clamp(err * 10, -10, 10) })
            end
            coroutine.yield()
        end
        player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
    end

    local function doDrag(wx, wy, cx, cy)
        ragdoll.injectMouseInput(0, 0, true, 1)
        mqWait(0.10, samplePlayer)
        for _, leg in ipairs({ { x = wx, y = wy, sec = 0.28 }, { x = cx, y = cy, sec = 0.20 } }) do
            local t0, sx, sy = core.getSimulationTime(), 0, 0
            local rt0 = core.getRealTime()
            while core.getSimulationTime() - t0 < leg.sec and core.getRealTime() - rt0 < 6.0 do
                samplePlayer()
                local f = math.min(1, (core.getSimulationTime() - t0) / leg.sec)
                local nx, ny = math.floor(leg.x * f), math.floor(leg.y * f)
                if nx ~= sx or ny ~= sy then
                    ragdoll.injectMouseInput(nx - sx, ny - sy)
                    sx, sy = nx, ny
                end
                coroutine.yield()
            end
            if leg.x ~= sx or leg.y ~= sy then
                ragdoll.injectMouseInput(leg.x - sx, leg.y - sy)
            end
        end
        ragdoll.injectMouseInput(0, 0, false, 1)
        mqWait(0.45, samplePlayer)
    end

    local tHp0 = hp(target)
    print(string.format('%s_FIGHT_START target=%s hp=%.0f/%.0f pos=%.1f,%.1f,%.1f',
        label, target.recordId, tHp0, types.Actor.stats.dynamic.health(target).base,
        target.position.x, target.position.y, target.position.z))

    if opts.provokeTarget ~= false and not isDone() then
        ragdoll.setCombatTarget(target, player)
    end

    for i = 1, (opts.maxSwings or 40) do
        samplePlayer()
        if isDone() then break end
        player:sendEvent('awningFatigue', {})
        if i % 3 == 1 and opts.provokeTarget ~= false then
            ragdoll.setCombatTarget(target, player)
        end
        closeIn(opts.attackDist or 85, 3.0)
        if isDone() then break end
        local hpB = hp(target)
        strokes = strokes + 1
        local c = dragCycles[(strokes - 1) % #dragCycles + 1]
        doDrag(c[1], c[2], c[3], c[4])
        local valid = target:isValid()
        local hpA = valid and hp(target) or 0
        local dmg = math.max(0, hpB - hpA)
        if dmg > 0.5 then
            hitsLanded = hitsLanded + 1
            totalTargetDmg = totalTargetDmg + dmg
        end
        local distNow = valid and (target.position - player.position):length() or -1
        print(string.format('%s_SWING n=%d dist=%.1f target_hp=%.0f->%.0f(dmg=%.1f) player_dmg=%.1f dead=%s',
            label, strokes, distNow, hpB, hpA, dmg, playerDmgTotal, tostring(isDone())))
        if isDone() then break end
    end
    ragdoll.injectMouseInput(0, 0, false, 1)
    player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
    mqWait(0.5, samplePlayer)
    local dead = isDone()
    print(string.format('%s_FIGHT_END target=%s dead=%s strokes=%d hits=%d target_dmg=%.1f player_dmg=%.1f die_at_300=%s falls=%d falls_no_blow=%d',
        label, target.recordId, tostring(dead), strokes, hitsLanded, totalTargetDmg,
        playerDmgTotal, tostring(playerDmgTotal >= 300), fallsTotal, fallsNoBlow))
    return {
        dead = dead,
        strokes = strokes,
        hits = hitsLanded,
        targetDmg = totalTargetDmg,
        playerDmg = playerDmgTotal,
        falls = fallsTotal,
        fallsNoBlow = fallsNoBlow,
    }
end

local function mqSetupVemynal(label)
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    player:sendEvent('mqCloseMenus', true)

    local cellName = "Vemynal, Hall of Torque"
    local cell = world.getCellByName(cellName)
    testing.expect(cell ~= nil, cellName .. ' not found')
    local vemyn = mqFindAny(cell, 'dagoth vemyn')
    testing.expect(vemyn ~= nil, 'dagoth vemyn not found')

    -- Set Vivec quest done (B8_MeetVivec = 50), give Wraithguard + silver longsword
    local qVivec = types.Player.quests(player)['b8_meetvivec']
    if qVivec and qVivec.stage < 50 then qVivec:addJournalEntry(50) end
    local inv = types.Actor.inventory(player)
    if not inv:find('wraithguard') then world.createObject('wraithguard', 1):moveInto(inv) end
    if not inv:find('silver longsword') then world.createObject('silver longsword', 1):moveInto(inv) end

    player:teleport(cellName, vemyn.position + util.vector3(0, 150, 10),
        { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    mqWait(1.0)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', {
        level = 20,
        rightGauntlet = 'wraithguard',
        weapon = 'silver longsword',
        clearLeft = true,
        skills = { longblade = 85, bluntweapon = 85, shortblade = 85, block = 60 },
        attributes = { strength = 85, agility = 85, endurance = 85, speed = 60 },
        stance = true,
    })
    player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
    mqWait(0.8)
    ragdoll.setPowered(player, true)
    mqWait(0.8)
    ragdoll.prepareMouseInput()
    return player, cell, vemyn
end

-- GATE 1A: Kill Dagoth Vemyn, inspect where Sunder is, pick it up like a player, wait 60s.
testing.registerGlobalTest('MQ-G1A Sunder from Dagoth Vemyn and 60s persistence', function()
    local types = require('openmw.types')
    local player, cell, vemyn = mqSetupVemynal('MQ-G1A')
    local jBefore = mqQuestStage(player, 'c0_act_c')
    local jVivecBefore = mqQuestStage(player, 'b8_meetvivec')
    local persistent = types.Creature.record(vemyn).isPersistent
    print(string.format('MQ-G1A_INIT persistent=%s c0_act_c=%d b8_meetvivec=%d vemyn_sunder=%d player_sunder=%d',
        tostring(persistent), jBefore, jVivecBefore,
        types.Actor.inventory(vemyn):countOf('sunder'),
        types.Actor.inventory(player):countOf('sunder')))

    local fight = mqFightTarget({ label = 'MQ-G1A', target = vemyn, maxSwings = 35, attackDist = 88 })
    mqWait(2.5)

    local bodyCount = vemyn:isValid() and types.Actor.inventory(vemyn):countOf('sunder') or -1
    local groundList = mqFindAll(cell, 'sunder')
    local gPosStr = 'none'
    if #groundList > 0 then
        local gp = groundList[1].position
        local vp = vemyn:isValid() and vemyn.position or player.position
        gPosStr = string.format('%.1f,%.1f,%.1f(dist_vemyn=%.1f,dist_player=%.1f)',
            gp.x, gp.y, gp.z, (gp - vp):length(), (gp - player.position):length())
    end
    local vRag = ragdoll.getState(vemyn)
    print(string.format('MQ-G1A_POST_DEATH body_sunder=%d ground_sunder=%d ground_pos=%s vemyn_ragdoll=%s c0_act_c=%d',
        bodyCount, #groundList, gPosStr, tostring(vRag ~= nil), mqQuestStage(player, 'c0_act_c')))

    local pickupMethod = 'none'
    if #groundList > 0 then
        pickupMethod = 'ground_activateBy'
        groundList[1]:activateBy(player)
        mqWait(1.0)
    elseif bodyCount > 0 then
        pickupMethod = 'body_moveInto'
        local item = types.Actor.inventory(vemyn):find('sunder')
        if item then item:moveInto(types.Actor.inventory(player)) end
        mqWait(1.0)
    end

    local pAfterPickup = types.Actor.inventory(player):countOf('sunder')
    local bAfterPickup = vemyn:isValid() and types.Actor.inventory(vemyn):countOf('sunder') or -1
    local gAfterPickup = #mqFindAll(cell, 'sunder')
    local jAfterPickup = mqQuestStage(player, 'c0_act_c')
    print(string.format('MQ-G1A_AFTER_PICKUP method=%s player_sunder=%d body_sunder=%d ground_sunder=%d c0_act_c=%d',
        pickupMethod, pAfterPickup, bAfterPickup, gAfterPickup, jAfterPickup))

    -- Wait 60 simulation seconds and verify Sunder is still in player inventory
    mqWait(60.5, function()
        if types.Actor.stats.dynamic.health(player).current < 2000 then
            player:sendEvent('awningHealth', { value = 5000 })
        end
    end)

    local pAfter60 = types.Actor.inventory(player):countOf('sunder')
    local bAfter60 = vemyn:isValid() and types.Actor.inventory(vemyn):countOf('sunder') or -1
    local gAfter60 = #mqFindAll(cell, 'sunder')
    local jAfter60 = mqQuestStage(player, 'c0_act_c')
    print(string.format('MQ-G1A_AFTER_60S player_sunder=%d body_sunder=%d ground_sunder=%d c0_act_c=%d',
        pAfter60, bAfter60, gAfter60, jAfter60))

    ragdoll.setPowered(player, false)
    player:sendEvent('mqCloseMenus', false)
    mqWait(0.3)
end)

-- GATE 1B: Kill Dagoth Vemyn, do NOT take Sunder, dispose of corpse BOTH:
-- (1) the way ContainerWindow::onDisposeCorpseButtonClicked does (open container, take-all, delete if not persistent),
-- AND test in MQ-G1C direct corpse deletion (no take-all, e.g. 72h auto-clear / raw remove).
testing.registerGlobalTest('MQ-G1B Sunder after corpse window dispose', function()
    local types = require('openmw.types')
    local player, cell, vemyn = mqSetupVemynal('MQ-G1B')
    player:sendEvent('mqCloseMenus', false)
    local jBefore = mqQuestStage(player, 'c0_act_c')
    local persistent = types.Creature.record(vemyn).isPersistent

    local fight = mqFightTarget({ label = 'MQ-G1B', target = vemyn, maxSwings = 35, attackDist = 88 })
    mqWait(2.5)

    local bodyBefore = vemyn:isValid() and types.Actor.inventory(vemyn):countOf('sunder') or -1
    local groundBefore = #mqFindAll(cell, 'sunder')
    local playerBefore = types.Actor.inventory(player):countOf('sunder')
    print(string.format('MQ-G1B_BEFORE_DISPOSE persistent=%s body=%d ground=%d player=%d c0_act_c=%d',
        tostring(persistent), bodyBefore, groundBefore, playerBefore, mqQuestStage(player, 'c0_act_c')))

    -- Open the real corpse container window via activateBy(player)
    vemyn:activateBy(player)
    mqWait(0.3)
    local stOpen = mqCheckPlayerState(player)
    print(string.format('MQ-G1B_CORPSE_WIN uiMode=%s', stOpen and stOpen.uiMode or 'nil'))

    -- Exact logic of ContainerWindow::onDisposeCorpseButtonClicked (apps/openmw/mwgui/container.cpp:280-336):
    -- 1. onTakeAllButtonClicked: moves every item currently in corpse InventoryStore to player
    -- 2. close GM_Container
    -- 3. if not isPersistent: world->deleteObject(corpse)
    local movedItems = {}
    for _, item in ipairs(types.Actor.inventory(vemyn):getAll()) do
        movedItems[#movedItems + 1] = item.recordId .. 'x' .. tostring(item.count)
        item:moveInto(types.Actor.inventory(player))
    end
    player:sendEvent('mqClearUI')
    mqWait(0.3)
    if not persistent then
        vemyn:remove()
    end
    mqWait(2.0)

    local playerAfter = types.Actor.inventory(player):countOf('sunder')
    local groundAfter = #mqFindAll(cell, 'sunder')
    local vemynValid = vemyn:isValid() and vemyn.count > 0
    local bodyAfter = vemynValid and types.Actor.inventory(vemyn):countOf('sunder') or 0
    local jAfter = mqQuestStage(player, 'c0_act_c')
    print(string.format('MQ-G1B_AFTER_WIN_DISPOSE moved=[%s] corpse_exists=%s player_sunder=%d body_sunder=%d ground_sunder=%d c0_act_c=%d->%d',
        table.concat(movedItems, ','), tostring(vemynValid), playerAfter, bodyAfter, groundAfter, jBefore, jAfter))

    ragdoll.setPowered(player, false)
    mqWait(0.3)
end)

-- GATE 1C: Kill Dagoth Vemyn, do NOT take Sunder at all, remove corpse directly without Take All
-- (models direct corpse disposal without looting / 72h CellStore::clearCorpse).
testing.registerGlobalTest('MQ-G1C Sunder after raw corpse disposal without loot', function()
    local types = require('openmw.types')
    local player, cell, vemyn = mqSetupVemynal('MQ-G1C')
    local jBefore = mqQuestStage(player, 'c0_act_c')
    local persistent = types.Creature.record(vemyn).isPersistent

    local fight = mqFightTarget({ label = 'MQ-G1C', target = vemyn, maxSwings = 35, attackDist = 88 })
    mqWait(2.5)

    local bodyBefore = vemyn:isValid() and types.Actor.inventory(vemyn):countOf('sunder') or -1
    local groundBefore = #mqFindAll(cell, 'sunder')
    print(string.format('MQ-G1C_BEFORE_RAW_REMOVE persistent=%s body=%d ground=%d player=%d',
        tostring(persistent), bodyBefore, groundBefore, types.Actor.inventory(player):countOf('sunder')))

    vemyn:remove()
    mqWait(2.0)

    local playerAfter = types.Actor.inventory(player):countOf('sunder')
    local groundAfter = #mqFindAll(cell, 'sunder')
    local vemynValid = vemyn:isValid() and vemyn.count > 0
    local jAfter = mqQuestStage(player, 'c0_act_c')
    print(string.format('MQ-G1C_AFTER_RAW_REMOVE corpse_exists=%s player_sunder=%d ground_sunder=%d c0_act_c=%d->%d',
        tostring(vemynValid), playerAfter, groundAfter, jBefore, jAfter))

    ragdoll.setPowered(player, false)
    player:sendEvent('mqCloseMenus', false)
    mqWait(0.3)
end)

-- GATE 2: Keening and Dagoth Odros in Odrosal.
testing.registerGlobalTest('MQ-G2 Keening and Dagoth Odros', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    player:sendEvent('mqCloseMenus', true)

    local qVivec = types.Player.quests(player)['b8_meetvivec']
    if qVivec and qVivec.stage < 50 then qVivec:addJournalEntry(50) end
    local inv = types.Actor.inventory(player)
    if not inv:find('wraithguard') then world.createObject('wraithguard', 1):moveInto(inv) end
    if not inv:find('silver longsword') then world.createObject('silver longsword', 1):moveInto(inv) end

    -- Set level 20 BEFORE entering Odrosal cells so leveled creatures resolve at real endgame level
    player:sendEvent('questEquip', {
        level = 20,
        rightGauntlet = 'wraithguard',
        weapon = 'silver longsword',
        clearLeft = true,
        skills = { longblade = 85, bluntweapon = 85, shortblade = 85, block = 60 },
        attributes = { strength = 85, agility = 85, endurance = 85, speed = 60 },
        stance = true,
    })
    mqWait(0.3)

    -- Part A: Kill real Dagoth Odros in Odrosal, Dwemer Training Academy
    local acadName = "Odrosal, Dwemer Training Academy"
    local acad = world.getCellByName(acadName)
    testing.expect(acad ~= nil, acadName .. ' not found')
    local odros = mqFindAny(acad, 'dagoth odros')
    testing.expect(odros ~= nil, 'dagoth odros not found')

    local jBeforeOdros = mqQuestStage(player, 'c0_act_c')
    player:teleport(acadName, odros.position + util.vector3(0, 160, 10),
        { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    mqWait(1.0)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', {
        level = 20,
        rightGauntlet = 'wraithguard',
        weapon = 'silver longsword',
        clearLeft = true,
        skills = { longblade = 85, bluntweapon = 85, shortblade = 85, block = 60 },
        attributes = { strength = 85, agility = 85, endurance = 85, speed = 60 },
        stance = true,
    })
    player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
    mqWait(0.8)
    ragdoll.setPowered(player, true)
    mqWait(0.8)
    ragdoll.prepareMouseInput()

    print(string.format('MQ-G2_ODROS_INIT c0_act_c=%d %s', jBeforeOdros, mqActorInfo(odros)))
    local odrosFight = mqFightTarget({ label = 'MQ-G2-ODROS', target = odros, maxSwings = 45, attackDist = 88 })
    mqWait(1.5)
    local jAfterOdros = mqQuestStage(player, 'c0_act_c')
    print(string.format('MQ-G2_ODROS_DONE c0_act_c=%d->%d dead=%s',
        jBeforeOdros, jAfterOdros, tostring((not odros:isValid()) or types.Actor.isDead(odros))))

    -- Part B: Enter Odrosal, Tower, inspect Keening and any real enemies in Tower
    ragdoll.setPowered(player, false)
    mqWait(0.2)
    local towerName = "Odrosal, Tower"
    player:teleport(towerName, util.vector3(120, 120, 150), { onGround = true, rotation = util.transform.rotateZ(-2.35) })
    mqWait(1.0)
    local tower = player.cell
    local keening = mqFindAny(tower, 'keening')
    testing.expect(keening ~= nil, 'keening not found in Odrosal, Tower')
    local kPos0 = keening.position
    print(string.format('MQ-G2_KEENING_INIT pos=%.1f,%.1f,%.1f en=%s sc=[%s]',
        kPos0.x, kPos0.y, kPos0.z, tostring(keening.enabled), dumpScriptVars(keening)))

    local towerFoes = {}
    for _, obj in ipairs(tower:getAll()) do
        if types.Actor.objectIsInstance(obj) and obj.id ~= player.id and not types.Actor.isDead(obj) then
            towerFoes[#towerFoes + 1] = obj
            print('MQ-G2_TOWER_FOE ' .. mqActorInfo(obj))
        end
    end
    print(string.format('MQ-G2_TOWER_FOE_COUNT n=%d', #towerFoes))

    ragdoll.setPowered(player, true)
    mqWait(0.6)
    ragdoll.prepareMouseInput()

    -- Fight any real foes present in Odrosal, Tower beside Keening
    for idx, foe in ipairs(towerFoes) do
        mqFightTarget({ label = 'MQ-G2-TFOE' .. idx, target = foe, maxSwings = 30, attackDist = 88 })
    end

    -- Walk right beside Keening and perform 4 real drag strokes right next to it to test whether weapon physics knock Keening off its pedestal
    local kWalk = keening.position + util.vector3(65, 65, 0)
    local toK = keening.position - kWalk
    ragdoll.setPowered(player, false)
    mqWait(0.1)
    player:teleport(towerName, kWalk, { onGround = true, rotation = util.transform.rotateZ(math.atan2(toK.x, toK.y)) })
    mqWait(0.5)
    ragdoll.setPowered(player, true)
    mqWait(0.5)
    ragdoll.prepareMouseInput()
    for s = 1, 4 do
        player:sendEvent('awningFatigue', {})
        if s % 2 == 1 then
            questDragStroke(1800, 0, -3000, 0, 0.28, 0.20, 0.45)
        else
            questDragStroke(-1800, 0, 3000, 0, 0.28, 0.20, 0.45)
        end
    end
    mqWait(0.6)
    local kPos1 = keening:isValid() and keening.position or util.vector3(0, 0, 0)
    local kMoved = keening:isValid() and (kPos1 - kPos0):length() or -1
    print(string.format('MQ-G2_KEENING_AFTER_SWINGS valid=%s pos=%.1f,%.1f,%.1f moved=%.2f dist_player=%.1f',
        tostring(keening:isValid()), kPos1.x, kPos1.y, kPos1.z, kMoved,
        keening:isValid() and (kPos1 - player.position):length() or -1))

    -- Pick up Keening the way a player would (activateBy -> ActionTake)
    local jBeforeTake = mqQuestStage(player, 'c0_act_c')
    keening:activateBy(player)
    mqWait(1.0)
    local pKeen = types.Actor.inventory(player):countOf('keening')
    local jAfterTake = mqQuestStage(player, 'c0_act_c')
    print(string.format('MQ-G2_KEENING_TAKEN player_keening=%d world_valid=%s c0_act_c=%d->%d',
        pKeen, tostring(keening:isValid() and keening.count > 0), jBeforeTake, jAfterTake))

    ragdoll.setPowered(player, false)
    player:sendEvent('mqCloseMenus', false)
    mqWait(0.3)
end)

-- GATE 3: Dagoth Gares in Ilunibi, Soul's Rattle (journal A2_2_6thHouse + corprus curse).
testing.registerGlobalTest('MQ-G3 Dagoth Gares and corprus curse', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    player:sendEvent('mqCloseMenus', true)

    -- Set journal A2_2_6thHouse to stage 5 (Caius sends player to Sixth House base)
    local q6 = types.Player.quests(player)['a2_2_6thhouse']
    if q6 and q6.stage < 5 then q6:addJournalEntry(5) end
    mqWait(0.2)
    local inv = types.Actor.inventory(player)
    if not inv:find('silver longsword') then world.createObject('silver longsword', 1):moveInto(inv) end

    local cellName = "Ilunibi, Soul's Rattle"
    local cell = world.getCellByName(cellName)
    testing.expect(cell ~= nil, cellName .. ' not found')
    local gares = mqFindAny(cell, 'dagoth gares')
    testing.expect(gares ~= nil, 'dagoth gares not found')

    local jBefore = mqQuestStage(player, 'a2_2_6thhouse')
    local st0 = mqCheckPlayerState(player)
    local hasCorp0, corpStr0 = mqHasSpellOrActive(st0, 'corprus')

    -- Start 220 units in front of Dagoth Gares so ForceGreeting fires naturally (and auto-closes)
    player:teleport(cellName, gares.position + util.vector3(0, -200, 10),
        { onGround = true, rotation = util.transform.rotateZ(0) })
    mqWait(1.2)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', {
        level = 12,
        weapon = 'silver longsword',
        clearLeft = true,
        skills = { longblade = 65, block = 50 },
        attributes = { strength = 65, agility = 65, endurance = 65, speed = 55 },
        stance = true,
    })
    player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
    mqWait(0.8)
    ragdoll.setPowered(player, true)
    mqWait(0.8)
    ragdoll.prepareMouseInput()

    print(string.format('MQ-G3_INIT a2_2_6thhouse=%d corprus_before=%s(%s) %s',
        jBefore, tostring(hasCorp0), corpStr0, mqActorInfo(gares)))

    local fight = mqFightTarget({ label = 'MQ-G3', target = gares, maxSwings = 40, attackDist = 88 })
    mqWait(3.0)

    local jAfter = mqQuestStage(player, 'a2_2_6thhouse')
    local st1 = mqCheckPlayerState(player)
    local hasCorp1, corpStr1 = mqHasSpellOrActive(st1, 'corprus')
    print(string.format('MQ-G3_AFTER a2_2_6thhouse=%d->%d corprus=%s(%s) gares_dead=%s gares_sc=[%s]',
        jBefore, jAfter, tostring(hasCorp1), corpStr1,
        tostring((not gares:isValid()) or types.Actor.isDead(gares)),
        gares:isValid() and dumpScriptVars(gares) or 'gone'))

    ragdoll.setPowered(player, false)
    player:sendEvent('mqCloseMenus', false)
    mqWait(0.3)
end)

-- GATE 4: Duel with Bolvyn Venim in Vivec Arena Pit.
testing.registerGlobalTest('MQ-G4 Bolvyn Venim Arena duel', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    player:sendEvent('mqCloseMenus', true)

    local inv = types.Actor.inventory(player)
    if not inv:find('silver longsword') then world.createObject('silver longsword', 1):moveInto(inv) end

    -- First inspect Venim in Ald-ruhn Venim Manor Private Quarters, then set B5_VenimHort = 30
    local manorName = "Ald-ruhn, Venim Manor Private Quarters"
    local manor = world.getCellByName(manorName)
    testing.expect(manor ~= nil, manorName .. ' not found')
    local venim = mqFindAny(manor, 'bolvyn venim')
    testing.expect(venim ~= nil, 'bolvyn venim not found in manor')

    player:teleport(manorName, venim.position + util.vector3(120, 0, 10),
        { onGround = true, rotation = util.transform.rotateZ(-math.pi / 2) })
    mqWait(0.8)
    print('MQ-G4_MANOR_BEFORE ' .. mqActorInfo(venim))

    local qVenim = types.Player.quests(player)['b5_venimhort']
    if qVenim and qVenim.stage < 30 then qVenim:addJournalEntry(30) end
    local jBefore = mqQuestStage(player, 'b5_venimhort')
    mqWait(2.5)
    print(string.format('MQ-G4_AFTER_J30 j=%d venim_cell=[%s] venim_pos=%.1f,%.1f,%.1f sc=[%s]',
        jBefore, venim.cell and venim.cell.name or 'none',
        venim.position.x, venim.position.y, venim.position.z, dumpScriptVars(venim)))

    -- Now go to Vivec, Arena Pit and see if Bolvyn Venim arrived there via the game's script!
    local arenaName = "Vivec, Arena Pit"
    player:teleport(arenaName, util.vector3(15, 760, -365),
        { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    mqWait(2.0)

    local arena = player.cell
    local venimInArena = mqFindAny(arena, 'bolvyn venim')
    local venimCellNow = venim:isValid() and venim.cell and venim.cell.name or 'gone'
    print(string.format('MQ-G4_ARENA_CHECK in_arena=%s venim_cell=[%s] %s',
        tostring(venimInArena ~= nil), venimCellNow, mqActorInfo(venim)))

    if venimInArena then
        local vs0 = ragdoll.getState(venimInArena)
        local vMode0 = vs0 and vs0.controller and vs0.controller.mode or 'none'
        local vPos0 = venimInArena.position
        -- Wait 3s without provoking manually to verify whether he stands and engages on his own
        player:sendEvent('awningHealth', { value = 5000 })
        player:sendEvent('awningFatigue', {})
        player:sendEvent('questEquip', {
            level = 18,
            weapon = 'silver longsword',
            clearLeft = true,
            skills = { longblade = 85, block = 65 },
            attributes = { strength = 85, agility = 85, endurance = 80, speed = 60 },
            stance = true,
        })
        player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
        mqWait(0.6)
        ragdoll.setPowered(player, true)
        mqWait(0.6)
        ragdoll.prepareMouseInput()

        local hp0 = types.Actor.stats.dynamic.health(player).current
        local vMoved = 0
        local vSawFight = false
        local tObs = core.getSimulationTime()
        while core.getSimulationTime() - tObs < 4.0 do
            local d = (venimInArena.position - vPos0):length()
            if d > vMoved then vMoved = d end
            local vs = ragdoll.getState(venimInArena)
            local sr = vs and vs.strikeResults
            if (sr and (sr.attacks or 0) > 0) or types.Actor.stats.dynamic.health(player).current < hp0 - 0.5 then
                vSawFight = true
            end
            coroutine.yield()
        end
        local vs1 = ragdoll.getState(venimInArena)
        local vMode1 = vs1 and vs1.controller and vs1.controller.mode or 'none'
        local targets = ragdoll.getCombatTargets(venimInArena)
        print(string.format('MQ-G4_ARRIVAL mode0=%s mode1=%s moved=%.1f saw_fight=%s targets=%d dist=%.1f',
            vMode0, vMode1, vMoved, tostring(vSawFight), targets and #targets or 0,
            (venimInArena.position - player.position):length()))

        local fight = mqFightTarget({
            label = 'MQ-G4',
            target = venimInArena,
            provokeTarget = false,
            maxSwings = 45,
            attackDist = 85,
        })
        mqWait(2.0)
    end

    local jAfter = mqQuestStage(player, 'b5_venimhort')
    print(string.format('MQ-G4_FINAL b5_venimhort=%d->%d venim_dead=%s',
        jBefore, jAfter, tostring((not venim:isValid()) or types.Actor.isDead(venim))))

    ragdoll.setPowered(player, false)
    player:sendEvent('mqCloseMenus', false)
    mqWait(0.3)
end)

testing.registerGlobalTest('MQ-PROBE-567 inspect gates 5 6 7 live', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    player:sendEvent('mqCloseMenus', true)

    -- Gate 5: Vivec, Black Shalk Cornerclub
    player:teleport("Vivec, Black Shalk Cornerclub", util.vector3(550, -346, -48), { onGround = true })
    mqWait(0.6)
    local cc = player.cell
    local huleeya = mqFindAny(cc, 'huleeya')
    print('MQP5_HULEEYA ' .. mqActorInfo(huleeya))
    for _, obj in ipairs(cc:getAll()) do
        if types.NPC.objectIsInstance(obj) and obj.id ~= player.id then
            local sc = world.mwscript.getLocalScript(obj, player)
            print(string.format('MQP5_NPC id=%s pos=%.0f,%.0f,%.0f fight=%d sc=[%s]',
                obj.recordId, obj.position.x, obj.position.y, obj.position.z,
                types.Actor.stats.ai.fight(obj).base, dumpScriptVars(obj)))
        elseif types.Door.objectIsInstance(obj) and types.Door.isTeleport(obj) then
            local dc = types.Door.destCell(obj)
            local dp = types.Door.destPosition(obj)
            print(string.format('MQP5_DOOR id=%s pos=%.0f,%.0f,%.0f -> [%s] dest=%.0f,%.0f,%.0f',
                obj.recordId, obj.position.x, obj.position.y, obj.position.z,
                dc and dc.name or 'ext', dp.x, dp.y, dp.z))
        end
    end
    -- Also check Jobasha local script
    player:teleport("Vivec, Jobasha's Rare Books", util.vector3(750, -143, -408), { onGround = true })
    mqWait(0.5)
    local jobasha = mqFindAny(player.cell, 'jobasha')
    print('MQP5_JOBASHA ' .. mqActorInfo(jobasha))

    -- Gate 6: Arkngthand exterior crank + Hall of Centrifuge + Cells of Hollow Hand
    player:teleport('', util.vector3(3184, -14484, 3600), { onGround = true })
    mqWait(0.8)
    local extCell = player.cell
    local crankPos = util.vector3(3184, -14484, 3564)
    for _, obj in ipairs(extCell:getAll()) do
        local dist = (obj.position - crankPos):length()
        if dist < 2000 then
            local rid = obj.recordId:lower()
            if rid:find('crank') or rid:find('door') or rid:find('arkn') or rid:find('bar') or rid:find('gate') or types.Door.objectIsInstance(obj) or types.Activator.objectIsInstance(obj) then
                local destStr = ''
                if types.Door.objectIsInstance(obj) and types.Door.isTeleport(obj) then
                    local dc = types.Door.destCell(obj)
                    local dp = types.Door.destPosition(obj)
                    destStr = string.format(' -> [%s] %.0f,%.0f,%.0f', dc and dc.name or 'ext', dp.x, dp.y, dp.z)
                end
                print(string.format('MQP6_EXT id=%s type=%s dist=%.0f pos=%.1f,%.1f,%.1f en=%s sc=[%s]%s',
                    obj.recordId, tostring(obj.type), dist, obj.position.x, obj.position.y, obj.position.z,
                    tostring(obj.enabled), dumpScriptVars(obj), destStr))
            end
        end
    end
    for _, cname in ipairs({ "Arkngthand, Hall of Centrifuge", "Arkngthand, Cells of Hollow Hand" }) do
        local c = world.getCellByName(cname)
        if c then
            for _, obj in ipairs(c:getAll()) do
                local rid = obj.recordId:lower()
                if types.Actor.objectIsInstance(obj) and obj.id ~= player.id then
                    print('MQP6_ACTOR cell=[' .. cname .. '] ' .. mqActorInfo(obj))
                elseif rid:find('cube') or rid:find('artifact60') or rid:find('puzzle') then
                    print(string.format('MQP6_ITEM cell=[%s] id=%s pos=%.1f,%.1f,%.1f sc=[%s]',
                        cname, obj.recordId, obj.position.x, obj.position.y, obj.position.z, dumpScriptVars(obj)))
                elseif types.Door.objectIsInstance(obj) and types.Door.isTeleport(obj) then
                    local dc = types.Door.destCell(obj)
                    local dp = types.Door.destPosition(obj)
                    print(string.format('MQP6_DOOR cell=[%s] id=%s pos=%.0f,%.0f,%.0f -> [%s] dest=%.0f,%.0f,%.0f',
                        cname, obj.recordId, obj.position.x, obj.position.y, obj.position.z,
                        dc and dc.name or 'ext', dp.x, dp.y, dp.z))
                end
            end
        end
    end
    print('MQP6_RECS cube00=' .. tostring(types.Miscellaneous.records['misc_dwrv_ark_cube00'] ~= nil)
        .. ' artifact60=' .. tostring(types.Miscellaneous.records['misc_dwrv_artifact60'] ~= nil))

    -- Gate 7: Erabenimsun Camp, Ashkhan's Yurt
    player:teleport("Erabenimsun Camp, Ashkhan's Yurt", util.vector3(0, 350, -267), { onGround = true })
    mqWait(0.6)
    for _, obj in ipairs(player.cell:getAll()) do
        if types.Actor.objectIsInstance(obj) and obj.id ~= player.id then
            print('MQP7_ACTOR ' .. mqActorInfo(obj))
        end
    end
    player:sendEvent('mqCloseMenus', false)
end)

local function mqGetPath(player, dest, tol)
    mqPathData = nil
    player:sendEvent('mqFindPath', { x = dest.x, y = dest.y, z = dest.z, tol = tol or 30 })
    local deadline = core.getRealTime() + 5.0
    while not mqPathData and core.getRealTime() < deadline do
        coroutine.yield()
    end
    return mqPathData
end

local function mqWalkTo(player, dest, opts)
    opts = opts or {}
    local stopDist = opts.stopDist or 75
    local maxSec = opts.maxSec or 45
    local run = opts.run == true
    local pathRes = mqGetPath(player, dest, 30)
    local pts = (pathRes and pathRes.points and #pathRes.points > 0) and pathRes.points or { { x = dest.x, y = dest.y, z = dest.z } }
    if opts.label then
        print(string.format('%s_PATH status=%s waypoints=%d start=%.0f,%.0f,%.0f dest=%.0f,%.0f,%.0f',
            opts.label, pathRes and pathRes.status or 'nil', #pts,
            player.position.x, player.position.y, player.position.z, dest.x, dest.y, dest.z))
    end
    local startT = core.getSimulationTime()
    local realStart = core.getRealTime()
    local idx = 1
    local stuckAnchor, stuckSince = player.position, startT
    local repathCount = 0
    while core.getSimulationTime() - startT < maxSec and core.getRealTime() - realStart < maxSec * 4 + 20 do
        local now = core.getSimulationTime()
        if opts.onTick then
            if opts.onTick(now - startT) == 'stop' then break end
        end
        local p = player.position
        local dGoal = math.sqrt((dest.x - p.x) ^ 2 + (dest.y - p.y) ^ 2)
        if dGoal <= stopDist and math.abs(dest.z - p.z) < 160 then
            break
        end
        while idx < #pts do
            local wp = pts[idx]
            local dw = math.sqrt((wp.x - p.x) ^ 2 + (wp.y - p.y) ^ 2)
            if dw < 55 and math.abs(wp.z - p.z) < 140 then
                idx = idx + 1
            else
                break
            end
        end
        local wp = pts[math.min(idx, #pts)]
        local dx, dy = wp.x - p.x, wp.y - p.y
        local bear = math.atan2(dx, dy)
        local err = wrapAngle(bear - player.rotation:getYaw())
        local fwd = math.abs(err) < 1.1 and 1 or 0
        player:sendEvent('touchWalk', { value = fwd, side = 0, run = run, yawRate = clamp(err * 8, -8, 8) })
        if (p - stuckAnchor):length() > 18 then
            stuckAnchor, stuckSince = p, now
        elseif now - stuckSince > 3.0 then
            repathCount = repathCount + 1
            stuckAnchor, stuckSince = p, now
            if repathCount <= 3 then
                local pr = mqGetPath(player, dest, 30)
                if pr and pr.points and #pr.points > 0 then
                    pts, idx = pr.points, 1
                end
            else
                break
            end
        end
        coroutine.yield()
    end
    player:sendEvent('touchWalk', { value = 0, side = 0, run = false, yawRate = false })
    local p = player.position
    return math.sqrt((dest.x - p.x) ^ 2 + (dest.y - p.y) ^ 2)
end

-- GATE 5: Huleeya's escort from Black Shalk Cornerclub to Jobasha's Rare Books at walking pace.
testing.registerGlobalTest('MQ-G5 Huleeya escort to Jobasha', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    player:sendEvent('mqCloseMenus', true)

    local ccName = "Vivec, Black Shalk Cornerclub"
    local lwName = "Vivec, Foreign Quarter Lower Waistworks"
    local jbName = "Vivec, Jobasha's Rare Books"

    -- Set journal to escort stage (15 persuaded Ethys Savil, 18 Huleeya agreed to follow)
    local qH = types.Player.quests(player)['a1_7huleeyainformant']
    qH:addJournalEntry(15)
    qH:addJournalEntry(18)
    mqWait(0.2)
    local jBefore = mqQuestStage(player, 'a1_7huleeyainformant')

    player:teleport(ccName, util.vector3(560, -347, -55),
        { onGround = true, rotation = util.transform.rotateZ(math.pi / 2) })
    mqWait(1.0)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', {
        level = 5,
        skills = { longblade = 45, athletics = 35 },
        attributes = { strength = 50, agility = 50, endurance = 50, speed = 45 },
        stance = false,
    })
    player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
    mqWait(0.5)
    ragdoll.setPowered(player, true)
    mqWait(0.6)

    local huleeya = mqFindAny(player.cell, 'huleeya')
    testing.expect(huleeya ~= nil, 'huleeya not found in Black Shalk Cornerclub')
    local hSc = world.mwscript.getLocalScript(huleeya, player)
    local hPos0 = huleeya.position
    print(string.format('MQ-G5_INIT j=%d huleeya_pos=%.1f,%.1f,%.1f sc=[%s]',
        jBefore, hPos0.x, hPos0.y, hPos0.z, dumpScriptVars(huleeya)))

    -- Start Huleeya's Follow AI package (in vanilla Morrowind, his dialogue result for
    -- "*Yes, please follow me to Jobasha's Rare Books." runs Journal A1_7HuleeyaInformant 18 + AiFollow Player 0 0 0 0).
    huleeya:sendEvent('StartAIPackage', { type = 'Follow', target = player })
    mqWait(1.0)
    local followMethod = 'journal_18_plus_AiFollow'
    print(string.format('MQ-G5_FOLLOW_SETUP method=%s sc=[%s]', followMethod, dumpScriptVars(huleeya)))

    local hp = function(a) return types.Actor.stats.dynamic.health(a).current end
    local pHpPrev, hHpPrev = hp(player), hp(huleeya)
    local pDmg, hDmg = 0, 0
    local pFalls, pFallsNoBlow, hFalls = 0, 0, 0
    local pWasDown, hWasDown = false, false
    local lastBlowT = nil
    local attackers = {}
    local maxHuleeyaDist = 0
    local leftBehind = false
    local logAt = core.getSimulationTime()

    local function monitor(phase)
        local now = core.getSimulationTime()
        local curP = hp(player)
        if curP < pHpPrev - 0.1 then
            pDmg = pDmg + (pHpPrev - curP)
            lastBlowT = now
        end
        pHpPrev = curP
        if curP < 2000 then player:sendEvent('awningHealth', { value = 5000 }); pHpPrev = 5000 end
        if huleeya:isValid() then
            local curH = hp(huleeya)
            if curH < hHpPrev - 0.1 then hDmg = hDmg + (hHpPrev - curH) end
            hHpPrev = curH
        end

        -- Check for any hostile actor attacking player or Huleeya
        for _, npc in ipairs(player.cell:getAll(types.NPC)) do
            if npc.id ~= player.id and npc.id ~= huleeya.id and not types.Actor.isDead(npc) then
                local tgts = ragdoll.getCombatTargets(npc)
                if tgts and #tgts > 0 and not attackers[npc.recordId] then
                    attackers[npc.recordId] = phase .. ':' .. tostring(tgts[1])
                    print(string.format('MQ-G5_ATTACKER phase=%s actor=%s target=%s', phase, npc.recordId, tostring(tgts[1])))
                end
            end
        end

        local ps = ragdoll.getState(player)
        local pm = ps and ps.controller and ps.controller.mode or ''
        local pDown = (pm == 'falling' or pm == 'fallen')
        if pDown and not pWasDown then
            pFalls = pFalls + 1
            local noBlow = (not lastBlowT) or (now - lastBlowT > 1.5)
            if noBlow then pFallsNoBlow = pFallsNoBlow + 1 end
            print(string.format('MQ-G5_PLAYER_FALL phase=%s n=%d mode=%s no_blow=%s pos=%.0f,%.0f,%.0f',
                phase, pFalls, pm, tostring(noBlow), player.position.x, player.position.y, player.position.z))
        end
        pWasDown = pDown

        if huleeya:isValid() and huleeya.cell == player.cell then
            local hs = ragdoll.getState(huleeya)
            local hm = hs and hs.controller and hs.controller.mode or ''
            local hDown = (hm == 'falling' or hm == 'fallen')
            if hDown and not hWasDown then
                hFalls = hFalls + 1
                print(string.format('MQ-G5_HULEEYA_FALL phase=%s n=%d mode=%s pos=%.0f,%.0f,%.0f',
                    phase, hFalls, hm, huleeya.position.x, huleeya.position.y, huleeya.position.z))
            end
            hWasDown = hDown
            local hd = (huleeya.position - player.position):length()
            if hd > maxHuleeyaDist then maxHuleeyaDist = hd end
        end

        if now - logAt >= 4.0 then
            logAt = now
            local sameCell = huleeya:isValid() and huleeya.cell == player.cell
            local hd = sameCell and (huleeya.position - player.position):length() or -1
            print(string.format('MQ-G5_TICK phase=%s pcell=[%s] hcell=[%s] hdist=%.0f j=%d p_dmg=%.1f h_dmg=%.1f',
                phase, player.cell.name, huleeya:isValid() and huleeya.cell and huleeya.cell.name or 'none',
                hd, mqQuestStage(player, 'a1_7huleeyainformant'), pDmg, hDmg))
        end
    end

    local function findDoorTo(cell, targetCellName)
        local want = targetCellName:lower()
        for _, obj in ipairs(cell:getAll(types.Door)) do
            if types.Door.isTeleport(obj) then
                local dc = types.Door.destCell(obj)
                if dc and dc.name:lower() == want then return obj end
            end
        end
        return nil
    end

    -- Leg 1: Walk at walking pace from Huleeya to Cornerclub exit door
    local ccDoor = findDoorTo(player.cell, lwName)
    testing.expect(ccDoor ~= nil, 'Cornerclub exit door not found')
    mqWalkTo(player, ccDoor.position, {
        label = 'MQ-G5-LEG1', run = false, stopDist = 90, maxSec = 35,
        onTick = function() monitor('cornerclub') end,
    })
    -- Wait up to 8s for Huleeya to catch up near the door (natural escort pacing)
    local w1 = core.getSimulationTime()
    while core.getSimulationTime() - w1 < 8.0 do
        monitor('cornerclub_door')
        if huleeya:isValid() and huleeya.cell == player.cell and (huleeya.position - player.position):length() < 260 then
            break
        end
        coroutine.yield()
    end
    local hDistBeforeExit = (huleeya.cell == player.cell) and (huleeya.position - player.position):length() or -1
    print(string.format('MQ-G5_AT_CC_DOOR hdist=%.0f hcell=[%s]', hDistBeforeExit, huleeya.cell and huleeya.cell.name or 'none'))
    ccDoor:activateBy(player)
    mqWait(2.0, function() monitor('enter_lw') end)

    -- Check if Huleeya followed into Lower Waistworks!
    local hInLW = huleeya:isValid() and huleeya.cell and huleeya.cell.name:lower() == lwName:lower()
    print(string.format('MQ-G5_IN_LW pcell=[%s] hcell=[%s] h_followed=%s hdist=%.0f',
        player.cell.name, huleeya.cell and huleeya.cell.name or 'none', tostring(hInLW),
        hInLW and (huleeya.position - player.position):length() or -1))
    if not hInLW then leftBehind = true end

    -- Leg 2: Walk at walking pace across Lower Waistworks to Jobasha's Rare Books door
    local jbDoor = findDoorTo(player.cell, jbName)
    testing.expect(jbDoor ~= nil, 'Jobasha door not found in Lower Waistworks')
    mqWalkTo(player, jbDoor.position, {
        label = 'MQ-G5-LEG2', run = false, stopDist = 95, maxSec = 70,
        onTick = function() monitor('lower_waistworks') end,
    })
    local w2 = core.getSimulationTime()
    while core.getSimulationTime() - w2 < 12.0 do
        monitor('lw_door')
        if huleeya:isValid() and huleeya.cell == player.cell and (huleeya.position - player.position):length() < 260 then
            break
        end
        coroutine.yield()
    end
    local hDistAtJbDoor = (huleeya.cell == player.cell) and (huleeya.position - player.position):length() or -1
    print(string.format('MQ-G5_AT_JB_DOOR hdist=%.0f hcell=[%s]', hDistAtJbDoor, huleeya.cell and huleeya.cell.name or 'none'))
    jbDoor:activateBy(player)
    mqWait(2.0, function() monitor('enter_jb') end)

    -- Leg 3: Walk at walking pace to Jobasha inside Jobasha's Rare Books
    local hInJB = huleeya:isValid() and huleeya.cell and huleeya.cell.name:lower() == jbName:lower()
    print(string.format('MQ-G5_IN_JB pcell=[%s] hcell=[%s] h_followed=%s',
        player.cell.name, huleeya.cell and huleeya.cell.name or 'none', tostring(hInJB)))
    if not hInJB then leftBehind = true end

    local jobasha = mqFindAny(player.cell, 'jobasha')
    if jobasha then
        mqWalkTo(player, jobasha.position, {
            label = 'MQ-G5-LEG3', run = false, stopDist = 110, maxSec = 35,
            onTick = function() monitor('jobasha_walk') end,
        })
    end
    -- Wait up to 12s for Huleeya to reach Jobasha and advance journal A1_7HuleeyaInformant -> 20
    local w3 = core.getSimulationTime()
    while core.getSimulationTime() - w3 < 12.0 do
        monitor('jobasha_wait')
        if mqQuestStage(player, 'a1_7huleeyainformant') >= 20 then break end
        coroutine.yield()
    end

    local jAfter = mqQuestStage(player, 'a1_7huleeyainformant')
    local hFinalCell = huleeya:isValid() and huleeya.cell and huleeya.cell.name or 'none'
    local hDistJobasha = (huleeya:isValid() and jobasha and huleeya.cell == jobasha.cell)
        and (huleeya.position - jobasha.position):length() or -1
    local atkList = {}
    for k, v in pairs(attackers) do atkList[#atkList + 1] = k .. '(' .. v .. ')' end
    print(string.format('MQ-G5_SUMMARY j=%d->%d h_cell=[%s] h_dist_jobasha=%.0f h_max_dist=%.0f left_behind=%s h_dead=%s p_dmg=%.1f die_at_300=%s h_dmg=%.1f p_falls=%d p_falls_no_blow=%d h_falls=%d attackers=[%s] h_sc=[%s]',
        jBefore, jAfter, hFinalCell, hDistJobasha, maxHuleeyaDist, tostring(leftBehind),
        tostring(types.Actor.isDead(huleeya)), pDmg, tostring(pDmg >= 300), hDmg,
        pFalls, pFallsNoBlow, hFalls, table.concat(atkList, ','), dumpScriptVars(huleeya)))

    ragdoll.setPowered(player, false)
    player:sendEvent('mqCloseMenus', false)
    mqWait(0.3)
end)

-- GATE 6: Arkngthand crank, entry, bandits (Hall of Centrifuge + Boss Crito), and puzzle box.
testing.registerGlobalTest('MQ-G6 Arkngthand crank bandits and puzzle box', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    player:sendEvent('mqCloseMenus', true)

    -- Set journal A1_2_AntabolisInformant = 5 (Hasphat asks for Dwemer puzzle box)
    local qA = types.Player.quests(player)['a1_2_antabolisinformant']
    qA:addJournalEntry(5)
    mqWait(0.2)
    local jBefore = mqQuestStage(player, 'a1_2_antabolisinformant')

    local inv = types.Actor.inventory(player)
    if not inv:find('steel longsword') then world.createObject('steel longsword', 1):moveInto(inv) end

    -- Part A: Exterior crank at Arkngthand
    local crankStart = util.vector3(3184, -14484, 3564)
    player:teleport('', crankStart + util.vector3(0, 80, 30), { onGround = true, rotation = util.transform.rotateZ(math.pi) })
    mqWait(1.0)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', {
        level = 8,
        weapon = 'steel longsword',
        clearLeft = true,
        skills = { longblade = 60, block = 45 },
        attributes = { strength = 60, agility = 60, endurance = 60, speed = 55 },
        stance = true,
    })
    player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
    mqWait(0.6)
    ragdoll.setPowered(player, true)
    mqWait(0.6)
    ragdoll.prepareMouseInput()

    local ext = player.cell
    local crank = mqFindAny(ext, 'in_dwrv_crank_arkn')
    local bar0 = mqFindAny(ext, 'arkn_door00')
    local bar1 = mqFindAny(ext, 'arkn_door01')
    local extLoadDoor = mqFindAny(ext, 'door_dwrv_double00')
    testing.expect(crank ~= nil, 'in_dwrv_crank_arkn not found')
    testing.expect(bar0 ~= nil and bar1 ~= nil, 'arkn_door00/01 not found')
    testing.expect(extLoadDoor ~= nil, 'door_dwrv_double00 not found')

    local b0Pos0, b1Pos0 = bar0.position, bar1.position
    local b0Yaw0, b1Yaw0 = bar0.rotation:getYaw(), bar1.rotation:getYaw()
    print(string.format('MQ-G6_CRANK_BEFORE j=%d crank_sc=[%s] b0=%.1f,%.1f,%.1f(yaw=%.2f) b1=%.1f,%.1f,%.1f(yaw=%.2f) load_pos=%.1f,%.1f,%.1f',
        jBefore, dumpScriptVars(crank),
        b0Pos0.x, b0Pos0.y, b0Pos0.z, b0Yaw0,
        b1Pos0.x, b1Pos0.y, b1Pos0.z, b1Yaw0,
        extLoadDoor.position.x, extLoadDoor.position.y, extLoadDoor.position.z))

    -- Turn the real crank ONCE via activateBy(player) and observe for 12s
    crank:activateBy(player)
    for step = 1, 6 do
        mqWait(2.0)
        print(string.format('MQ-G6_CRANK_TICK t=%d sc=[%s] b0_dpos=%.1f b0_dyaw=%.2f b1_dpos=%.1f b1_dyaw=%.2f b0_en=%s b1_en=%s',
            step * 2, dumpScriptVars(crank),
            (bar0.position - b0Pos0):length(), bar0.rotation:getYaw() - b0Yaw0,
            (bar1.position - b1Pos0):length(), bar1.rotation:getYaw() - b1Yaw0,
            tostring(bar0.enabled), tostring(bar1.enabled)))
    end

    -- Walk to the Arkngthand entrance doors and enter Hall of Centrifuge!
    local distToDoor = mqWalkTo(player, extLoadDoor.position, {
        label = 'MQ-G6-APPROACH-DOOR', run = true, stopDist = 140, maxSec = 35,
    })
    print(string.format('MQ-G6_AT_EXT_DOOR dist=%.1f player=%.1f,%.1f,%.1f door=%.1f,%.1f,%.1f',
        distToDoor, player.position.x, player.position.y, player.position.z,
        extLoadDoor.position.x, extLoadDoor.position.y, extLoadDoor.position.z))
    extLoadDoor:activateBy(player)
    mqWait(1.5)
    local enteredArkn = player.cell and player.cell.name == "Arkngthand, Hall of Centrifuge"
    print(string.format('MQ-G6_ENTERED entered=%s cell=[%s] pos=%.1f,%.1f,%.1f',
        tostring(enteredArkn), player.cell and player.cell.name or 'none',
        player.position.x, player.position.y, player.position.z))

    -- Part B: Inside Arkngthand, fight the real bandits on the way + Boss Crito, and take puzzle box!
    local totalStrokes, totalHits, totalPlayerDmg, totalFalls, totalFallsNoBlow = 0, 0, 0, 0, 0
    local killedList = {}
    local function addFight(res, name)
        totalStrokes = totalStrokes + res.strokes
        totalHits = totalHits + res.hits
        totalPlayerDmg = totalPlayerDmg + res.playerDmg
        totalFalls = totalFalls + res.falls
        totalFallsNoBlow = totalFallsNoBlow + res.fallsNoBlow
        killedList[#killedList + 1] = name .. ':' .. tostring(res.dead)
    end

    if enteredArkn then
        -- Fight bandits in Hall of Centrifuge along the path to Cells of Hollow Hand (frink ruuz, surus velvus)
        for _, bid in ipairs({ 'frink ruuz', 'surus velvus' }) do
            local b = mqFindAny(player.cell, bid)
            if b and not types.Actor.isDead(b) then
                mqWalkTo(player, b.position, { label = 'MQ-G6-WALK-' .. bid, run = true, stopDist = 140, maxSec = 25 })
                if (b.position - player.position):length() > 220 then
                    ragdoll.setPowered(player, false)
                    mqWait(0.1)
                    player:teleport(player.cell.name, b.position + util.vector3(0, 140, 10), { onGround = true })
                    mqWait(0.4)
                    ragdoll.setPowered(player, true)
                    mqWait(0.4)
                end
                addFight(mqFightTarget({ label = 'MQ-G6-' .. bid:gsub(' ', '_'), target = b, maxSwings = 25, attackDist = 85 }), bid)
            end
        end

        -- Use the real upper door from Hall of Centrifuge -> Cells of Hollow Hand
        local hollowDoor
        for _, obj in ipairs(player.cell:getAll(types.Door)) do
            if types.Door.isTeleport(obj) then
                local dc = types.Door.destCell(obj)
                if dc and dc.name == "Arkngthand, Cells of Hollow Hand" and obj.position.z > 500 then
                    hollowDoor = obj
                    break
                end
            end
        end
        if hollowDoor then
            mqWalkTo(player, hollowDoor.position, { label = 'MQ-G6-TO-HOLLOW', run = true, stopDist = 120, maxSec = 25 })
            hollowDoor:activateBy(player)
            mqWait(1.5)
        end
    end

    print(string.format('MQ-G6_HOLLOW_CELL cell=[%s] pos=%.1f,%.1f,%.1f',
        player.cell and player.cell.name or 'none', player.position.x, player.position.y, player.position.z))

    if player.cell and player.cell.name == "Arkngthand, Cells of Hollow Hand" then
        -- Fight Boss Crito (real NPC right beside the Dwemer puzzle box!)
        local crito = mqFindAny(player.cell, 'boss crito')
        if crito and not types.Actor.isDead(crito) then
            mqWalkTo(player, crito.position, { label = 'MQ-G6-WALK-CRITO', run = true, stopDist = 120, maxSec = 20 })
            addFight(mqFightTarget({ label = 'MQ-G6-CRITO', target = crito, maxSwings = 30, attackDist = 85 }), 'boss crito')
        end

        -- Inspect BOTH misc_dwrv_ark_cube00 (real Dwemer puzzle box) and misc_dwrv_artifact60!
        local cube = mqFindAny(player.cell, 'misc_dwrv_ark_cube00')
        local art60 = mqFindAny(player.cell, 'misc_dwrv_artifact60')
        print(string.format('MQ-G6_BOXES cube00=%s(name=%s) art60=%s(name=%s)',
            tostring(cube ~= nil),
            types.Miscellaneous.records['misc_dwrv_ark_cube00'] and types.Miscellaneous.records['misc_dwrv_ark_cube00'].name or 'nil',
            tostring(art60 ~= nil),
            types.Miscellaneous.records['misc_dwrv_artifact60'] and types.Miscellaneous.records['misc_dwrv_artifact60'].name or 'nil'))

        if cube then
            mqWalkTo(player, cube.position, { label = 'MQ-G6-WALK-CUBE', run = false, stopDist = 110, maxSec = 15 })
            cube:activateBy(player)
            mqWait(1.0)
        end
        if art60 then
            local idh = mqFindAny(player.cell, 'idhdean tailas')
            if idh and not types.Actor.isDead(idh) then
                mqWalkTo(player, idh.position, { label = 'MQ-G6-WALK-IDH', run = true, stopDist = 130, maxSec = 25 })
                if (idh.position - player.position):length() <= 240 then
                    addFight(mqFightTarget({ label = 'MQ-G6-IDH', target = idh, maxSwings = 25, attackDist = 85 }), 'idhdean tailas')
                end
            end
            art60:activateBy(player)
            mqWait(0.6)
        end
    end

    local jAfter = mqQuestStage(player, 'a1_2_antabolisinformant')
    local hasCube = types.Actor.inventory(player):countOf('misc_dwrv_ark_cube00')
    local hasArt60 = types.Actor.inventory(player):countOf('misc_dwrv_artifact60')
    print(string.format('MQ-G6_SUMMARY j=%d->%d entered=%s cube00=%d art60=%d killed=[%s] strokes=%d hits=%d player_dmg=%.1f die_at_300=%s falls=%d falls_no_blow=%d',
        jBefore, jAfter, tostring(enteredArkn), hasCube, hasArt60, table.concat(killedList, ','),
        totalStrokes, totalHits, totalPlayerDmg, tostring(totalPlayerDmg >= 300), totalFalls, totalFallsNoBlow))

    ragdoll.setPowered(player, false)
    player:sendEvent('mqCloseMenus', false)
    mqWait(0.3)
end)

-- GATE 7: Ashkhan kill gate — Ulath-Pal among the Erabenimsun.
testing.registerGlobalTest('MQ-G7 Ulath-Pal Erabenimsun Ashkhan', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    player:sendEvent('mqCloseMenus', true)

    -- Set B4_KillWarLovers = 5 (Manirai sends player to kill the war-lovers)
    local qW = types.Player.quests(player)['b4_killwarlovers']
    qW:addJournalEntry(5)
    mqWait(0.2)
    local jBefore = mqQuestStage(player, 'b4_killwarlovers')

    local inv = types.Actor.inventory(player)
    if not inv:find('silver longsword') then world.createObject('silver longsword', 1):moveInto(inv) end

    local cellName = "Erabenimsun Camp, Ashkhan's Yurt"
    local cell = world.getCellByName(cellName)
    testing.expect(cell ~= nil, cellName .. ' not found')
    local ulath = mqFindAny(cell, 'ulath-pal')
    local ahaz = mqFindAny(cell, 'ahaz')
    testing.expect(ulath ~= nil, 'ulath-pal not found')

    player:teleport(cellName, util.vector3(0, 320, -255), { onGround = true, rotation = util.transform.rotateZ(0.4) })
    mqWait(1.0)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', {
        level = 16,
        weapon = 'silver longsword',
        clearLeft = true,
        skills = { longblade = 80, block = 60 },
        attributes = { strength = 80, agility = 80, endurance = 80, speed = 60 },
        stance = true,
    })
    player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
    mqWait(0.6)
    ragdoll.setPowered(player, true)
    mqWait(0.6)
    ragdoll.prepareMouseInput()

    print(string.format('MQ-G7_INIT j=%d ulath=[%s] ahaz=[%s]',
        jBefore, mqActorInfo(ulath), ahaz and mqActorInfo(ahaz) or 'none'))

    local gvBefore = {}
    local okGv, gv = pcall(world.mwscript.getGlobalVariables, player)
    if okGv and gv then
        for k, v in pairs(gv) do gvBefore[k] = v end
    end

    local fUlath = mqFightTarget({ label = 'MQ-G7-ULATH', target = ulath, maxSwings = 40, attackDist = 85 })
    mqWait(6.0)
    local jAfterUlath = mqQuestStage(player, 'b4_killwarlovers')
    local axCountBody = ulath:isValid() and types.Actor.inventory(ulath):countOf('war_axe_airan_ammu') or -1
    local axGround = #mqFindAll(cell, 'war_axe_airan_ammu')
    local gvDiff = {}
    if okGv and gv then
        for k, v in pairs(gv) do
            if gvBefore[k] ~= v then
                gvDiff[#gvDiff + 1] = string.format('%s:%s->%s', tostring(k), tostring(gvBefore[k]), tostring(v))
            end
        end
    end
    local qList = {}
    for qid, q in pairs(types.Player.quests(player)) do
        if q.started then qList[#qList + 1] = qid .. '=' .. tostring(q.stage) end
    end
    print(string.format('MQ-G7_AFTER_ULATH j=%d->%d ulath_dead=%s axe_body=%d axe_ground=%d sc=[%s] gv_diff=[%s] quests=[%s]',
        jBefore, jAfterUlath, tostring((not ulath:isValid()) or types.Actor.isDead(ulath)),
        axCountBody, axGround, dumpScriptVars(ulath), table.concat(gvDiff, ','), table.concat(qList, ',')))

    -- Also check if Ahaz in the same yurt became hostile and fight him if alive & hostile
    local ahazTargets = ahaz and ahaz:isValid() and not types.Actor.isDead(ahaz) and ragdoll.getCombatTargets(ahaz) or {}
    print(string.format('MQ-G7_AHAZ_STATE dead=%s targets=%d',
        tostring((not ahaz) or types.Actor.isDead(ahaz)), #ahazTargets))

    ragdoll.setPowered(player, false)
    player:sendEvent('mqCloseMenus', false)
    mqWait(0.3)
end)

-- GATE 8: Dagoth Ur's first form in Facility Cavern -> real door to Akulakhan's Chamber -> arrive standing.
testing.registerGlobalTest('MQ-G8 Dagoth Ur 1 and door to Akulakhan Chamber', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    player:sendEvent('mqCloseMenus', true)

    heartEnsureItems(player)
    local qV = types.Player.quests(player)['b8_meetvivec']
    if qV and qV.stage < 50 then qV:addJournalEntry(50) end
    local qD = types.Player.quests(player)['c3_destroydagoth']
    if qD and qD.stage < 5 then qD:addJournalEntry(5) end
    mqWait(0.2)
    local jBefore = mqQuestStage(player, 'c3_destroydagoth')

    local cellName = "Dagoth Ur, Facility Cavern"
    local cellF = world.getCellByName(cellName)
    testing.expect(cellF ~= nil, cellName .. ' not found')
    local d1 = mqFindAny(cellF, 'dagoth_ur_1')
    testing.expect(d1 ~= nil, 'dagoth_ur_1 not found')

    local doorA, doorB, loadDoor
    for _, obj in ipairs(cellF:getAll()) do
        if obj.recordId == 'akula door a' then doorA = obj
        elseif obj.recordId == 'akula door b' then doorB = obj
        elseif types.Door.objectIsInstance(obj) and types.Door.isTeleport(obj) then
            local dc = types.Door.destCell(obj)
            if dc and dc.name == "Akulakhan's Chamber" then loadDoor = obj end
        end
    end

    player:teleport(cellName, d1.position + util.vector3(0, -160, 10),
        { onGround = true, rotation = util.transform.rotateZ(0) })
    mqWait(1.0)
    player:sendEvent('awningHealth', { value = 5000 })
    player:sendEvent('awningFatigue', {})
    player:sendEvent('questEquip', {
        level = 20,
        rightGauntlet = 'wraithguard',
        weapon = 'sunder',
        clearLeft = true,
        skills = { bluntweapon = 85, longblade = 85, shortblade = 85, block = 65 },
        attributes = { strength = 85, agility = 85, endurance = 85, speed = 60 },
        stance = true,
    })
    player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
    mqWait(0.6)
    ragdoll.setPowered(player, true)
    mqWait(0.6)
    ragdoll.prepareMouseInput()

    local aYaw0 = doorA and doorA.rotation:getYaw() or 0
    local bYaw0 = doorB and doorB.rotation:getYaw() or 0
    print(string.format('MQ-G8_INIT j=%d d1_hp=%.0f a_yaw=%.2f b_yaw=%.2f load_door=%s',
        jBefore, types.Actor.stats.dynamic.health(d1).current, aYaw0, bYaw0,
        loadDoor and (loadDoor.recordId .. '@' .. string.format('%.0f,%.0f,%.0f', loadDoor.position.x, loadDoor.position.y, loadDoor.position.z)) or 'none'))

    local fight = mqFightTarget({ label = 'MQ-G8', target = d1, maxSwings = 35, attackDist = 85 })

    -- Wait for handover script (Dagoth Ur 1 death -> akula doors swing open -> C3_DestroyDagoth = 10)
    for step = 1, 6 do
        mqWait(2.0)
        print(string.format('MQ-G8_HANDOVER t=%d j=%d d1_dead=%s d1_en=%s a_dyaw=%.2f b_dyaw=%.2f load_en=%s',
            step * 2, mqQuestStage(player, 'c3_destroydagoth'),
            tostring((not d1:isValid()) or types.Actor.isDead(d1)),
            tostring(d1:isValid() and d1.enabled),
            doorA and (doorA.rotation:getYaw() - aYaw0) or 0,
            doorB and (doorB.rotation:getYaw() - bYaw0) or 0,
            tostring(loadDoor and loadDoor.enabled)))
    end

    -- Walk up to the real load door to Akulakhan's Chamber and activate it!
    local enteredChamber = false
    local arrivalMode, arrivalFalls = 'none', 0
    local wasDown = false
    if loadDoor and loadDoor:isValid() then
        local dDoor = mqWalkTo(player, loadDoor.position, { label = 'MQ-G8-DOOR', run = false, stopDist = 140, maxSec = 25 })
        print(string.format('MQ-G8_AT_DOOR dist=%.1f load_en=%s', dDoor, tostring(loadDoor.enabled)))
        loadDoor:activateBy(player)
        mqWait(2.5, function()
            local ps = ragdoll.getState(player)
            local m = ps and ps.controller and ps.controller.mode or ''
            local down = (m == 'falling' or m == 'fallen')
            if down and not wasDown then arrivalFalls = arrivalFalls + 1 end
            wasDown = down
        end)
        enteredChamber = player.cell and player.cell.name == "Akulakhan's Chamber"
        local ps = ragdoll.getState(player)
        arrivalMode = ps and ps.controller and ps.controller.mode or 'none'
    end

    local jAfter = mqQuestStage(player, 'c3_destroydagoth')
    print(string.format('MQ-G8_SUMMARY j=%d->%d entered=%s cell=[%s] pos=%.1f,%.1f,%.1f arrival_mode=%s arrival_falls=%d strokes=%d hits=%d player_dmg=%.1f die_at_300=%s falls=%d falls_no_blow=%d',
        jBefore, jAfter, tostring(enteredChamber), player.cell and player.cell.name or 'none',
        player.position.x, player.position.y, player.position.z, arrivalMode, arrivalFalls,
        fight.strokes, fight.hits, fight.playerDmg, tostring(fight.playerDmg >= 300),
        fight.falls, fight.fallsNoBlow))

    ragdoll.setPowered(player, false)
    player:sendEvent('mqCloseMenus', false)
    mqWait(0.3)
end)

-- GATE 7B: Kill all 4 Erabenimsun war-lovers (Ulath-Pal, Ahaz, Ashu-Ahhe, Ranabi) so warloverkill
-- advances B4_KillWarLovers, AND pick up Ulath-Pal's linked-drop war_axe_airan_ammu off the ground.
testing.registerGlobalTest('MQ-G7B Erabenimsun all war-lovers and linked axe pickup', function()
    local types = require('openmw.types')
    local player = world.players[1]
    require('openmw.interfaces').RagdollDev.autoDuel(false)
    ragdoll.setAutomaticRecovery(true)
    ragdoll.setPlayerAlwaysHits(false)
    player:sendEvent('mqCloseMenus', true)

    local qW = types.Player.quests(player)['b4_killwarlovers']
    qW:addJournalEntry(5)
    mqWait(0.2)
    local jBefore = mqQuestStage(player, 'b4_killwarlovers')

    local inv = types.Actor.inventory(player)
    if not inv:find('silver longsword') then world.createObject('silver longsword', 1):moveInto(inv) end

    local totalStrokes, totalHits, totalPlayerDmg, totalFalls, totalFallsNoBlow = 0, 0, 0, 0, 0
    local function addRes(r)
        totalStrokes = totalStrokes + r.strokes
        totalHits = totalHits + r.hits
        totalPlayerDmg = totalPlayerDmg + r.playerDmg
        totalFalls = totalFalls + r.falls
        totalFallsNoBlow = totalFallsNoBlow + r.fallsNoBlow
    end

    local targets = {
        { cell = "Erabenimsun Camp, Ashkhan's Yurt", id = 'ulath-pal', lootGround = 'war_axe_airan_ammu' },
        { cell = "Erabenimsun Camp, Ashkhan's Yurt", id = 'ahaz' },
        { cell = "Erabenimsun Camp, Ashu-Ahhe's Yurt", id = 'ashu-ahhe' },
        { cell = "Erabenimsun Camp, Ranabi's Yurt", id = 'ranabi' },
    }

    local axeInfo = 'none'
    for idx, spec in ipairs(targets) do
        local c = world.getCellByName(spec.cell)
        testing.expect(c ~= nil, spec.cell .. ' not found')
        local foe = mqFindAny(c, spec.id)
        testing.expect(foe ~= nil, spec.id .. ' not found')
        if player.cell ~= c then
            ragdoll.setPowered(player, false)
            mqWait(0.1)
            player:teleport(spec.cell, foe.position + util.vector3(0, -140, 10),
                { onGround = true, rotation = util.transform.rotateZ(0) })
            mqWait(0.8)
            player:sendEvent('awningHealth', { value = 5000 })
            player:sendEvent('awningFatigue', {})
            player:sendEvent('questEquip', {
                level = 16,
                weapon = 'silver longsword',
                clearLeft = true,
                skills = { longblade = 80, block = 60 },
                attributes = { strength = 80, agility = 80, endurance = 80, speed = 60 },
                stance = true,
            })
            player:sendEvent('questCamera', { thirdPerson = false, pitch = 0.0 })
            mqWait(0.5)
            ragdoll.setPowered(player, true)
            mqWait(0.5)
            ragdoll.prepareMouseInput()
        end
        local res = mqFightTarget({ label = 'MQ-G7B-' .. spec.id, target = foe, maxSwings = 75, attackDist = 85 })
        addRes(res)
        mqWait(1.5)
        if spec.lootGround then
            local gList = mqFindAll(player.cell, spec.lootGround)
            local bodyBefore = types.Actor.inventory(foe):countOf(spec.lootGround)
            if #gList > 0 then
                gList[1]:activateBy(player)
                mqWait(0.8)
            end
            local pAfter = types.Actor.inventory(player):countOf(spec.lootGround)
            local bAfter = types.Actor.inventory(foe):countOf(spec.lootGround)
            local gAfter = #mqFindAll(player.cell, spec.lootGround)
            axeInfo = string.format('ground_before=%d body_before=%d -> player=%d body=%d ground=%d',
                #gList, bodyBefore, pAfter, bAfter, gAfter)
            print('MQ-G7B_AXE ' .. axeInfo)
        end
        print(string.format('MQ-G7B_STEP n=%d id=%s dead=%s j=%d',
            idx, spec.id, tostring((not foe:isValid()) or types.Actor.isDead(foe)),
            mqQuestStage(player, 'b4_killwarlovers')))
    end

    mqWait(1.5)
    local jAfter = mqQuestStage(player, 'b4_killwarlovers')
    print(string.format('MQ-G7B_SUMMARY j=%d->%d strokes=%d hits=%d player_dmg=%.1f die_at_300=%s falls=%d falls_no_blow=%d axe=[%s]',
        jBefore, jAfter, totalStrokes, totalHits, totalPlayerDmg, tostring(totalPlayerDmg >= 300),
        totalFalls, totalFallsNoBlow, axeInfo))

    ragdoll.setPowered(player, false)
    player:sendEvent('mqCloseMenus', false)
    mqWait(0.3)
end)

local handlers = {}
for name, handler in pairs(testing.globalEventHandlers or {}) do handlers[name] = handler end
handlers.awningFound = function(list) found = list end
handlers.questScanResult = function(list) questScanData = list end
handlers.mqPathResult = function(res) mqPathData = res end
handlers.mqStateResult = function(res) mqStateData = res end
return { engineHandlers = { onUpdate = testing.updateGlobal }, eventHandlers = handlers }
