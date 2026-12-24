-- KINETIC DUEL (NET-02): full online PvP global match coordinator.
-- Manages Best-of-N match flow (lobby -> 3-2-1 countdown -> fight -> round over -> match over -> rematch),
-- full loadout/spellbook arming, and dynamic opponent appearance + gear puppet syncing.
-- The host is the referee: it sets the rules, starts the rounds and decides them.
-- The joining game only reports its own knockdown, so both always show one score.
local core = require('openmw.core')
local net = require('openmw.kineticnet')
local types = require('openmw.types')
local util = require('openmw.util')
local world = require('openmw.world')
local duelData = require('kinetic_duel_data')

local ARENA_CELL = 'OpenMW Ragdoll Test Floor'
local SPOT = { host = util.vector3(0, -180, 128), join = util.vector3(0, 180, 128) }
if net.bot() then SPOT = { host = util.vector3(0, -45, 128), join = util.vector3(0, 45, 128) } end
local YAW = { host = 0, join = math.pi }
local ROUND_PAUSE = 4.0
local COUNTDOWN_SECONDS = 3.0
-- The opponent's game builds a body from a loadout: at most one a second.
local PUPPET_INTERVAL = 1.0
-- No greeting this long after connecting: the other game is an older build.
local HELLO_TIMEOUT = 5.0
local MAX_MESSAGES = 200
local MAX_MESSAGE_LENGTH = 512

local bestOf = net.bestOf()
local winsNeeded = math.floor(bestOf / 2) + 1
local tierIdx = net.tier()
local magicAllowed = net.magicAllowed()

local placed = false
local session = 0
local puppet
local puppetReady = false
local puppetCheck = 0
local givenToPlayer = {}

-- Match state: 'lobby' | 'countdown' | 'fighting' | 'judging' | 'round_over' | 'match_over'
-- 'judging': someone is down and the referee waits a moment for the other side.
local phase = 'lobby'
local roundNum = 0
local score = { mine = 0, theirs = 0 }
local myReady = false
local theirReady = false
local phaseUntil = 0
local myLoadoutSel = duelData.parseInitialLoadout(net.initialLoadout())
local theirLoadoutText = nil
local pendingLoadout = nil
local pendingLoadoutText = nil
local nextPuppetAt = 0
local nextStartAt = 0
-- nil until the other game's greeting arrives, then whether it runs these scripts.
local versionOk = nil
local helloDeadline = 0
-- The referee's notes for the round being fought.
local hostDown = false
local joinDown = false
local judgeAt = nil

local function side(mine)
    local host = net.isHost()
    if mine then return host and 'host' or 'join' end
    return host and 'join' or 'host'
end

local function player()
    return world.players[1]
end

local function tellPlayer(event, data)
    local p = player()
    if p then p:sendEvent(event, data or {}) end
end

local function opponentName()
    return duelData.cleanName(net.remoteName())
end

local function splitPipe(str)
    local parts = {}
    local idx = 1
    while true do
        local pos = str:find('|', idx, true)
        if not pos then
            parts[#parts + 1] = str:sub(idx)
            break
        end
        parts[#parts + 1] = str:sub(idx, pos - 1)
        idx = pos + 1
    end
    return parts
end

local function giveTo(actor, id, count)
    if not id then return end
    local ok, obj = pcall(world.createObject, id, count or 1)
    if ok and obj then obj:moveInto(types.Actor.inventory(actor)) end
end

local function clearGivenPlayerItems()
    local p = player()
    if not p then return end
    local inv = types.Actor.inventory(p)
    for _, id in ipairs(givenToPlayer) do
        for _, item in ipairs(inv:findAll(id)) do item:remove() end
    end
    givenToPlayer = {}
end

local function armLocalPlayer(sel)
    myLoadoutSel = sel or myLoadoutSel
    local p = player()
    if not p then return end
    clearGivenPlayerItems()
    local gear = duelData.loadout(myLoadoutSel.style, tierIdx, myLoadoutSel.armor, myLoadoutSel.material, magicAllowed)
    local function give(id, count)
        if not id then return end
        giveTo(p, id, count)
        givenToPlayer[#givenToPlayer + 1] = id
    end
    give(gear.weapon)
    give(gear.ammo, gear.ammoCount)
    give(gear.shield)
    for _, piece in ipairs(gear.equip) do give(piece) end
    if gear.armor.key == 'none' then
        for _, piece in ipairs({ 'common_shirt_01', 'common_pants_01', 'common_shoes_01' }) do
            give(piece)
        end
    end
    tellPlayer('KineticDuelApplyLoadout', {
        sel = myLoadoutSel,
        tierIdx = tierIdx,
        weapon = gear.weapon,
        ammo = gear.ammo,
        shield = gear.shield,
        equip = gear.equip,
        spells = gear.spells,
        stance = gear.stance,
        styleKey = gear.style.key,
        styleLabel = gear.style.label,
        armorKey = gear.armor.key,
        armorLabel = gear.armor.label,
    })
    if net.state() == 'connected' then
        local rec = types.NPC.record(p)
        net.send(duelData.encodeLoadout(myLoadoutSel, rec))
    end
end

local function placePlayer()
    local p = player()
    if not p then return end
    local mine = side(true)
    p:teleport(ARENA_CELL, SPOT[mine], { rotation = util.transform.rotateZ(YAW[mine]), onGround = true })
    tellPlayer('KineticDuelRestore', { tierIdx = tierIdx })
end

local function removePuppet()
    if puppet and puppet:isValid() then
        net.clearPuppet()
        puppet:remove()
    end
    puppet = nil
    puppetReady = false
end

local function populatePuppetInventory(actor, gear)
    local inv = types.Actor.inventory(actor)
    for _, item in ipairs(inv:getAll()) do item:remove() end
    giveTo(actor, gear.weapon)
    giveTo(actor, gear.ammo, gear.ammoCount)
    giveTo(actor, gear.shield)
    for _, piece in ipairs(gear.equip) do giveTo(actor, piece) end
    if gear.armor.key == 'none' then
        for _, piece in ipairs({ 'common_shirt_01', 'common_pants_01', 'common_shoes_01' }) do
            giveTo(actor, piece)
        end
    end
end

local function spawnPuppet(remoteSel)
    removePuppet()
    local p = player()
    if not p then return end
    local sel = remoteSel
    local app = duelData.appearances[sel.appearance] or duelData.appearances[1]
    local templateRec = types.NPC.record(p)
    if app.id and app.id ~= '' then
        local ok, found = pcall(types.NPC.record, app.id)
        if ok and found then templateRec = found end
    end
    local templateId = templateRec and templateRec.id or ''
    local cacheKey = table.concat({
        tostring(templateId),
        tostring(opponentName()),
        tostring((not app.id or app.id == '') and sel.race or ''),
        tostring((not app.id or app.id == '') and sel.isMale or ''),
        tostring((not app.id or app.id == '') and sel.head or ''),
        tostring((not app.id or app.id == '') and sel.hair or ''),
    }, '|')
    puppetRecordCache = puppetRecordCache or {}
    local recordId = puppetRecordCache[cacheKey]
    if not recordId then
        local draft = {
            template = templateRec,
            name = opponentName(),
            isEssential = false,
            isPersistent = false,
            isRespawning = false,
        }
        if (not app.id or app.id == '') and sel.race and sel.race ~= '' then
            draft.race = sel.race
            draft.isMale = sel.isMale
            if sel.head and sel.head ~= '' then draft.head = sel.head end
            if sel.hair and sel.hair ~= '' then draft.hair = sel.hair end
        end
        local okRec, record = pcall(function() return world.createRecord(types.NPC.createRecordDraft(draft)) end)
        if not okRec then
            record = world.createRecord(types.NPC.createRecordDraft({
                template = types.NPC.record(p),
                name = opponentName(),
                isEssential = false,
                isPersistent = false,
                isRespawning = false,
            }))
        end
        recordId = record.id
        puppetRecordCache[cacheKey] = recordId
    end
    puppet = world.createObject(recordId)
    local gear = duelData.loadout(sel.style, tierIdx, sel.armor, sel.material, magicAllowed)
    populatePuppetInventory(puppet, gear)
    local theirs = side(false)
    puppet:teleport(ARENA_CELL, SPOT[theirs], { rotation = util.transform.rotateZ(YAW[theirs]), onGround = true })
    puppet:addScript('kinetic_duel_puppet.lua', {
        weapon = gear.weapon,
        ammo = gear.ammo,
        shield = gear.shield,
        equip = gear.equip,
        stance = gear.stance,
    })
end

local function pushMatchState(extra)
    local payload = {
        phase = phase,
        round = roundNum,
        bestOf = bestOf,
        winsNeeded = winsNeeded,
        score = { mine = score.mine, theirs = score.theirs },
        myReady = myReady,
        theirReady = theirReady,
        versionOk = versionOk,
        countdown = phase == 'countdown' and math.max(0, phaseUntil - core.getRealTime()) or 0,
        tierIdx = tierIdx,
        magicAllowed = magicAllowed,
    }
    if extra then
        for k, v in pairs(extra) do payload[k] = v end
    end
    tellPlayer('KineticDuelState', payload)
end

local function beginCountdown(nextRound)
    roundNum = nextRound
    hostDown, joinDown, judgeAt = false, false, nil
    phase = 'countdown'
    phaseUntil = core.getRealTime() + COUNTDOWN_SECONDS
    placePlayer()
    pushMatchState()
    print(string.format('KINETIC_DUEL countdown round=%d score=%d:%d', roundNum, score.mine, score.theirs))
end

-- Referee only: the next round, with the score it starts from.
local function startRound(nextRound)
    net.send(string.format('start|%d|%d|%d', nextRound, score.mine, score.theirs))
    beginCountdown(nextRound)
end

local function tryStartMatch()
    if not net.isHost() or not versionOk or not (myReady and theirReady) then return end
    if phase ~= 'lobby' and phase ~= 'match_over' then return end
    score = { mine = 0, theirs = 0 }
    startRound(1)
end

-- winner: 'mine', 'theirs' or 'draw' (both down at once: the round is fought again).
local function closeRound(winner)
    judgeAt = nil
    local matchOver = score.mine >= winsNeeded or score.theirs >= winsNeeded
    print(string.format('KINETIC_DUEL %s winner=%s score=%d:%d bestOf=%d',
        matchOver and 'match over' or 'round over', winner, score.mine, score.theirs, bestOf))
    local extra = { roundWon = winner == 'mine', roundDraw = winner == 'draw' }
    if matchOver then
        phase = 'match_over'
        myReady = false
        theirReady = false
        phaseUntil = 0
        extra.matchWon = score.mine > score.theirs
    else
        phase = 'round_over'
        phaseUntil = core.getRealTime() + ROUND_PAUSE
    end
    pushMatchState(extra)
end

-- Both knockdowns must have time to arrive: the last blow of the one who fell
-- may still be on its way to the other (one round trip).
local function callJudge()
    if judgeAt then return end
    local ping = math.max(0, net.ping())
    judgeAt = core.getRealTime() + math.max(0.15, math.min(0.6, ping / 1000 + 0.1))
end

local function judge()
    local winner = 'draw'
    if hostDown and not joinDown then
        winner = 'theirs'
        score.theirs = score.theirs + 1
    elseif joinDown and not hostDown then
        winner = 'mine'
        score.mine = score.mine + 1
    end
    net.send(string.format('result|%d|%d|%d|%s', roundNum, score.mine, score.theirs,
        winner == 'mine' and 'host' or winner == 'theirs' and 'join' or 'draw'))
    closeRound(winner)
end

local function onHello(parts)
    local version = duelData.integer(parts[2], 1, 9999, 0)
    versionOk = version == duelData.WIRE_VERSION
    if not versionOk then
        print(string.format('KINETIC_DUEL the opponent runs another version (%d, this game %d)',
            version, duelData.WIRE_VERSION))
        pushMatchState()
        return
    end
    if not net.isHost() then
        -- The host's rules hold for both: other rules would dress the two bodies differently.
        local rules = {
            bestOf = duelData.integer(parts[3], 1, 7, 5),
            tier = duelData.integer(parts[4], 1, #duelData.tiers, 3),
            magic = parts[5] ~= '0',
        }
        if rules.bestOf % 2 == 0 then rules.bestOf = 5 end
        bestOf = rules.bestOf
        winsNeeded = math.floor(bestOf / 2) + 1
        if rules.tier ~= tierIdx or rules.magic ~= magicAllowed then
            tierIdx = rules.tier
            magicAllowed = rules.magic
            armLocalPlayer(myLoadoutSel)
        end
    end
    if net.bot() then
        myReady = true
        net.send('ready|1')
    end
    pushMatchState()
end

local function onMessage(text)
    if #text > MAX_MESSAGE_LENGTH then return end
    local parts = splitPipe(text)
    local kind = parts[1]
    local fromHost = not net.isHost()
    if kind == 'hp' then
        local base = duelData.number(parts[3], 1, 100000, 100)
        local cur = duelData.number(parts[2], 0, 100000, 0)
        tellPlayer('KineticDuelOpponentHealth', { current = cur, base = base })
        if puppet and puppet:isValid() then
            puppet:sendEvent('KineticDuelPuppetHealth', { current = cur, base = base })
        end
    elseif kind == 'hello' then
        onHello(parts)
    elseif kind == 'loadout' then
        if text ~= theirLoadoutText or not (puppet and puppet:isValid()) then
            pendingLoadout = duelData.decodeLoadout(parts)
            pendingLoadoutText = text
        else
            pendingLoadout = nil
        end
    elseif kind == 'ready' then
        theirReady = parts[2] == '1'
        pushMatchState()
        tryStartMatch()
    elseif kind == 'start' and fromHost then
        -- The referee's word, whatever this side still shows; once a second at most.
        local now = core.getRealTime()
        if not versionOk or now < nextStartAt then return end
        nextStartAt = now + 1
        score = {
            mine = duelData.integer(parts[4], 0, 7, 0),
            theirs = duelData.integer(parts[3], 0, 7, 0),
        }
        beginCountdown(duelData.integer(parts[2], 1, 99, 1))
    elseif kind == 'result' and fromHost then
        if phase ~= 'fighting' and phase ~= 'judging' and phase ~= 'countdown' then return end
        if duelData.integer(parts[2], 1, 99, 0) ~= roundNum then return end
        score = {
            mine = duelData.integer(parts[4], 0, 7, 0),
            theirs = duelData.integer(parts[3], 0, 7, 0),
        }
        closeRound(parts[5] == 'join' and 'mine' or parts[5] == 'host' and 'theirs' or 'draw')
    elseif kind == 'down' and not fromHost then
        if phase ~= 'fighting' and phase ~= 'judging' then return end
        if duelData.integer(parts[2], 1, 99, 0) ~= roundNum then return end
        joinDown = true
        callJudge()
    end
end

local function updatePuppet(now)
    if pendingLoadout and now >= nextPuppetAt
        and (not puppet or phase == 'lobby' or phase == 'round_over' or phase == 'match_over') then
        local sel = pendingLoadout
        theirLoadoutText = pendingLoadoutText
        pendingLoadout = nil
        nextPuppetAt = now + PUPPET_INTERVAL
        spawnPuppet(sel)
        tellPlayer('KineticDuelOpponentLoadout', { styleLabel = duelData.styles[sel.style].label })
    end
    -- Keep puppet bound across cell rebuilds.
    if puppet and puppetReady and now >= puppetCheck then
        puppetCheck = now + 1
        if puppet:isValid() and not net.isPuppet(puppet) then net.setPuppet(puppet) end
    end
end

local function onUpdate()
    if net.state() == 'off' then return end
    local p = player()
    if not p then return end
    if not placed then
        placed = true
        armLocalPlayer(myLoadoutSel)
        placePlayer()
        pushMatchState()
    end

    local now = core.getRealTime()
    if net.state() == 'connected' and net.session() ~= session then
        session = net.session()
        score = { mine = 0, theirs = 0 }
        roundNum = 0
        phase = 'lobby'
        myReady = false
        theirReady = false
        versionOk = nil
        helloDeadline = now + HELLO_TIMEOUT
        hostDown, joinDown, judgeAt = false, false, nil
        theirLoadoutText, pendingLoadout = nil, nil
        -- The body is built once, from the loadout that comes with the greeting.
        removePuppet()
        net.send(string.format('hello|%d|%d|%d|%s', duelData.WIRE_VERSION, bestOf, tierIdx,
            magicAllowed and '1' or '0'))
        net.send(duelData.encodeLoadout(myLoadoutSel, types.NPC.record(p)))
        pushMatchState()
    end

    for index, text in ipairs(net.receive()) do
        if index > MAX_MESSAGES then break end
        -- One bad message must not stop the ones after it.
        local ok, err = pcall(onMessage, text)
        if not ok then print('KINETIC_DUEL message dropped: ' .. tostring(err)) end
    end

    if net.state() ~= 'connected' then return end
    if versionOk == nil and now >= helloDeadline then
        versionOk = false
        pushMatchState()
    end
    updatePuppet(now)

    if judgeAt and now >= judgeAt then
        judge()
    elseif phase == 'countdown' and now >= phaseUntil then
        phase = 'fighting'
        pushMatchState()
        print(string.format('KINETIC_DUEL fight round=%d', roundNum))
    elseif phase == 'round_over' and now >= phaseUntil and net.isHost() then
        startRound(roundNum + 1)
    end
end

return {
    engineHandlers = { onUpdate = onUpdate },
    eventHandlers = {
        KineticDuelPuppetReady = function(data)
            if data.actor == puppet then
                puppetReady = true
                net.setPuppet(puppet)
            end
        end,
        KineticDuelSelectLoadout = function(sel)
            if phase == 'fighting' or phase == 'countdown' or phase == 'judging' then return end
            armLocalPlayer(sel)
        end,
        KineticDuelToggleReady = function()
            if net.state() ~= 'connected' or not versionOk then return end
            if phase ~= 'lobby' and phase ~= 'match_over' then return end
            myReady = not myReady
            net.send('ready|' .. (myReady and '1' or '0'))
            pushMatchState()
            tryStartMatch()
        end,
        KineticDuelDown = function()
            if phase ~= 'fighting' or net.state() ~= 'connected' then return end
            if net.isHost() then
                hostDown = true
                callJudge()
            else
                net.send('down|' .. tostring(roundNum))
            end
            phase = 'judging'
            pushMatchState()
        end,
    },
}
