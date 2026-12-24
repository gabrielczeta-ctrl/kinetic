-- KINETIC test arena, global half: puts you on the flat test floor, hands out
-- your loadout, spawns and clears the opponents. The menu is the player half
-- (kinetic_arena_player.lua); the data is kinetic_arena_data.lua.
local core = require('openmw.core')
local types = require('openmw.types')
local util = require('openmw.util')
local world = require('openmw.world')
local data = require('kinetic_arena_data')

local SANDBOX_CELL = 'OpenMW Ragdoll Test Floor'
local DUEL_ARENA_CELL = 'KINETIC Duel Arena'
local FALLBACK_ARENA_CELL = 'Vivec, Arena Pit'
local PIT_CENTER_X, PIT_CENTER_Y, PIT_SPAWN_Z, PIT_MAX_RADIUS = 14.0, 0.0, -440.0, 560.0

local placed = false
local sandboxMode = core.contentFiles.has('kinetic_arena_sandbox.omwscripts')
local properMode = core.contentFiles.has('kinetic_arena_proper.omwscripts')
local currentStage = 1
local fighters = {} -- { object, data, attached }
local given = {} -- { { id = recordId, count = count }, ... } handed to the player
local statusAt = 0
local returnAnchor = nil -- { cellName, isExterior, gridX, gridY, x, y, z, yaw }
local entryInventory = nil -- { [recordId] = count } snapshot on entering Duel Arena (duel mode)
local lastReportedInArena = nil
local pendingEnterTicks = 0

local function player() return world.players[1] end

local function isPitArena(cellName)
    return cellName == DUEL_ARENA_CELL or cellName == FALLBACK_ARENA_CELL
end

local function isInArena(p)
    if not p or not p.cell then return false end
    local n = p.cell.name
    return n == DUEL_ARENA_CELL or n == SANDBOX_CELL or n == FALLBACK_ARENA_CELL
end

local function snapshotInventory(p)
    local snap = {}
    if not p then return snap end
    for _, item in ipairs(types.Actor.inventory(p):getAll()) do
        local id = item.recordId
        snap[id] = (snap[id] or 0) + (item.count or 1)
    end
    return snap
end

local function trimInventoryToSnapshot(p, snapshot)
    if not p or not snapshot then return end
    local byId = {}
    for _, item in ipairs(types.Actor.inventory(p):getAll()) do
        local id = item.recordId
        if not byId[id] then byId[id] = { total = 0, items = {} } end
        local c = item.count or 1
        byId[id].total = byId[id].total + c
        byId[id].items[#byId[id].items + 1] = item
    end
    for id, bucket in pairs(byId) do
        local allowed = snapshot[id] or 0
        local excess = bucket.total - allowed
        if excess > 0 then
            for _, item in ipairs(bucket.items) do
                if excess <= 0 then break end
                local c = item.count or 1
                local take = math.min(excess, c)
                if take > 0 then
                    pcall(function() item:remove(take) end)
                    excess = excess - take
                end
            end
        end
    end
end

local function clearGivenGear(p)
    if not p or #given == 0 then return end
    local inventory = types.Actor.inventory(p)
    if sandboxMode then
        for _, entry in ipairs(given) do
            local id = type(entry) == 'table' and entry.id or entry
            for _, item in ipairs(inventory:findAll(id)) do pcall(function() item:remove() end) end
        end
    else
        -- In Duel Arena sparring mode, never delete items the player already owned before entering.
        local toRemove = {}
        for _, entry in ipairs(given) do
            local id = type(entry) == 'table' and entry.id or entry
            local cnt = type(entry) == 'table' and (entry.count or 1) or 1
            toRemove[id] = (toRemove[id] or 0) + cnt
        end
        for id, want in pairs(toRemove) do
            local items = inventory:findAll(id)
            local total = 0
            for _, item in ipairs(items) do total = total + (item.count or 1) end
            local floor = entryInventory and (entryInventory[id] or 0) or 0
            local excess = math.min(want, math.max(0, total - floor))
            for _, item in ipairs(items) do
                if excess <= 0 then break end
                local c = item.count or 1
                local take = math.min(excess, c)
                if take > 0 then
                    pcall(function() item:remove(take) end)
                    excess = excess - take
                end
            end
        end
    end
    given = {}
end

local clearFighters

local function teleportToStage(p, stageIndex)
    if not p or not sandboxMode then return end
    local idx = math.max(1, math.min(#data.stages, tonumber(stageIndex) or 1))
    local stage = data.stages[idx] or data.stages[1]
    clearFighters()
    local targetCell = nil
    if stage.isExterior then
        pcall(function() targetCell = world.getExteriorCell(stage.gridX, stage.gridY) end)
    else
        pcall(function() targetCell = world.getCellByName(stage.cell) end)
        if not targetCell and stage.fallbackCell then
            pcall(function() targetCell = world.getCellByName(stage.fallbackCell) end)
        end
        if not targetCell then
            pcall(function() targetCell = world.getCellByName(SANDBOX_CELL) end)
        end
    end
    if targetCell then
        p:teleport(targetCell, util.vector3(stage.x, stage.y, stage.z),
            { onGround = true, rotation = util.transform.rotateZ(stage.yaw or 0) })
        currentStage = idx
        p:sendEvent('KineticArenaStageChanged', { stage = currentStage, label = stage.label })
        print(string.format('KINETIC_ARENA STAGE [%d] %s', currentStage, stage.label))
    else
        print('KINETIC_ARENA failed to resolve stage cell for ' .. tostring(stage.label))
    end
end

local function notifyArenaState(p)
    if not p then return end
    local inArena = isInArena(p)
    -- Wait for deferred p:teleport() to complete right after entering the arena.
    if pendingEnterTicks > 0 then
        if inArena then
            pendingEnterTicks = 0
        else
            pendingEnterTicks = pendingEnterTicks - 1
            return
        end
    end
    -- If the player left sparring Duel Arena via Recall, Intervention, or console
    -- instead of the Return button, clean fighters and strip loaned/looted gear
    -- automatically so sparring equipment never leaks into the main playthrough.
    if not inArena and not sandboxMode and (returnAnchor ~= nil or entryInventory ~= nil or #given > 0) then
        clearFighters()
        clearGivenGear(p)
        if entryInventory then
            trimInventoryToSnapshot(p, entryInventory)
        end
        returnAnchor = nil
        entryInventory = nil
        pendingEnterTicks = 0
        lastReportedInArena = false
        p:sendEvent('KineticArenaState', { inArena = false, canReturn = false, sandbox = sandboxMode })
        p:sendEvent('KineticArenaExited', { sandbox = sandboxMode })
        print('KINETIC_ARENA EXITED externally: cleaned sparring gear and fighters')
        return
    end
    if inArena ~= lastReportedInArena then
        lastReportedInArena = inArena
        p:sendEvent('KineticArenaState', { inArena = inArena, canReturn = returnAnchor ~= nil, sandbox = sandboxMode })
    end
end

local function toggleDuelArena()
    local p = player()
    if not p or not p.cell then return end
    if isInArena(p) then
        -- Leave Duel Arena: clear spawned fighters, loaned gear, and any arena-looted items, then return.
        clearFighters()
        clearGivenGear(p)
        if not sandboxMode and entryInventory then
            trimInventoryToSnapshot(p, entryInventory)
        end
        local targetCell = nil
        local targetPos = util.vector3(-23760, -10550, 960)
        local targetYaw = 0
        if returnAnchor then
            if returnAnchor.isExterior then
                targetCell = world.getExteriorCell(returnAnchor.gridX, returnAnchor.gridY)
            elseif returnAnchor.cellName and returnAnchor.cellName ~= '' then
                pcall(function() targetCell = world.getCellByName(returnAnchor.cellName) end)
            end
            targetPos = util.vector3(returnAnchor.x, returnAnchor.y, returnAnchor.z)
            targetYaw = returnAnchor.yaw or 0
        else
            pcall(function() targetCell = world.getExteriorCell(-3, -2) end) -- Balmora fallback
        end
        if targetCell then
            p:teleport(targetCell, targetPos, { onGround = true, rotation = util.transform.rotateZ(targetYaw) })
        end
        returnAnchor = nil
        entryInventory = nil
        pendingEnterTicks = 0
        lastReportedInArena = false
        p:sendEvent('KineticArenaState', { inArena = false, canReturn = false, sandbox = sandboxMode })
        p:sendEvent('KineticArenaExited', { sandbox = sandboxMode })
        print('KINETIC_ARENA RETURNED to previous location')
    else
        -- Enter Duel Arena: snapshot location & inventory so "Take me back" restores cleanly.
        returnAnchor = {
            cellName = p.cell.name or '',
            isExterior = p.cell.isExterior,
            gridX = p.cell.gridX or 0,
            gridY = p.cell.gridY or 0,
            x = p.position.x,
            y = p.position.y,
            z = p.position.z,
            yaw = p.rotation:getYaw(),
        }
        if not sandboxMode then
            entryInventory = snapshotInventory(p)
        end
        clearFighters()
        local entered = pcall(function()
            local colosseum = world.getCellByName(DUEL_ARENA_CELL)
            p:teleport(colosseum, util.vector3(PIT_CENTER_X, -220, PIT_SPAWN_Z),
                { onGround = true, rotation = util.transform.rotateZ(0) })
        end)
        if not entered then
            entered = pcall(function()
                local fallback = world.getCellByName(FALLBACK_ARENA_CELL)
                p:teleport(fallback, util.vector3(PIT_CENTER_X, -220, PIT_SPAWN_Z),
                    { onGround = true, rotation = util.transform.rotateZ(0) })
            end)
        end
        if not entered then
            pcall(function()
                local flat = world.getCellByName(SANDBOX_CELL)
                p:teleport(flat, util.vector3(0, 0, 64), { onGround = true })
            end)
        end
        pendingEnterTicks = 5
        lastReportedInArena = true
        p:sendEvent('KineticArenaState', { inArena = true, canReturn = true, sandbox = sandboxMode })
        p:sendEvent('KineticArenaEntered', { canReturn = true, openMenu = true, sandbox = sandboxMode })
        print('KINETIC_ARENA ENTERED duel arena (' .. (sandboxMode and 'sandbox' or 'sparring') .. ')')
    end
end

-- Copies of game NPC records (not essential, not persistent), one per id.
local records = {}
local function recordFor(id, class)
    local key = id or 'player'
    if records[key] == nil then
        local ok, made = pcall(function()
            local template = key == 'player' and types.NPC.record(player()) or types.NPC.record(key)
            local draft = { template = template, isEssential = false, isPersistent = false, isRespawning = false }
            if key == 'player' then draft.name = 'Arena double' end
            if class then draft.class = class end
            return world.createRecord(types.NPC.createRecordDraft(draft))
        end)
        if not ok then print('KINETIC_ARENA no record for ' .. key .. ': ' .. tostring(made)) end
        records[key] = ok and made or false
    end
    return records[key] or nil
end

local function giveTo(actor, id, count)
    if not id then return end
    world.createObject(id, count or 1):moveInto(types.Actor.inventory(actor))
end

-- Cache of dynamically forged enchanted weapons for styles that lack a stock
-- base-game Fire/Frost/Shock weapon (e.g. Claymore, Warhammer, Spear, etc.).
local forgedEnchanted = {}
local elementLabels = {
    firedamage = 'Flame',
    frostdamage = 'Frost',
    shockdamage = 'Storm',
}
local function enchantedWeaponFor(style, baseWeaponId, effectId)
    if not style or not style.type then return nil end
    local existing = data.enchantedWeaponRecordId(style, effectId)
    if existing then return existing end
    if not baseWeaponId then return nil end
    local key = baseWeaponId .. ':' .. effectId
    if forgedEnchanted[key] ~= nil then return forgedEnchanted[key] or nil end
    local enchId = data.strikeEnchantmentId(effectId)
    if not enchId then
        forgedEnchanted[key] = false
        return nil
    end
    local ok, made = pcall(function()
        local baseRec = types.Weapon.record(baseWeaponId)
        if not baseRec then return nil end
        local prefix = elementLabels[effectId] or 'Enchanted'
        local draft = types.Weapon.createRecordDraft({
            template = baseRec,
            name = prefix .. ' ' .. (baseRec.name or baseWeaponId),
            enchant = enchId,
            enchantCapacity = math.max(baseRec.enchantCapacity or 0, 120),
        })
        return world.createRecord(draft)
    end)
    if ok and made and made.id then
        forgedEnchanted[key] = made.id
        return made.id
    end
    forgedEnchanted[key] = false
    return nil
end

clearFighters = function()
    for _, f in ipairs(fighters) do
        if f.object and f.object:isValid() then pcall(function() f.object:remove() end) end
    end
    fighters = {}
    -- Also sweep our dedicated arena cells for any orphaned non-player actors
    -- (e.g., from saves made before fighter persistence was added). Never touch
    -- Vivec, Arena Pit so vanilla quest NPCs remain untouched.
    local p = player()
    for _, cellName in ipairs({ DUEL_ARENA_CELL, SANDBOX_CELL }) do
        local ok, cell = pcall(world.getCellByName, cellName)
        if ok and cell then
            for _, actor in ipairs(cell:getAll(types.NPC)) do
                if actor ~= p and actor:isValid() then pcall(function() actor:remove() end) end
            end
            for _, actor in ipairs(cell:getAll(types.Creature)) do
                if actor:isValid() then pcall(function() actor:remove() end) end
            end
        end
    end
end

local function forward()
    local yaw = player().rotation:getYaw()
    return util.vector3(math.sin(yaw), math.cos(yaw), 0), util.vector3(math.cos(yaw), -math.sin(yaw), 0), yaw
end

local function spawnFighters(s)
    local p = player()
    if not p then return end
    if not sandboxMode and not isInArena(p) then return end
    clearFighters()

    local count, distance, randomMode
    if sandboxMode then
        count = data.counts[s.count] or 1
        distance = (data.distances[s.distance] or data.distances[1])[1]
        randomMode = s.foeRandom or 1
    else
        count = data.duelCounts[s.count] or 1
        local distIdx = data.duelDistanceIndices[s.distance] or 1
        distance = (data.distances[distIdx] or data.distances[1])[1]
        randomMode = (s.foeRandom == 2) and 2 or 1
    end

    local cat, roster = data.rosterFor(sandboxMode, s.foeCategory)
    local ahead, right, yaw = forward()
    math.randomseed(math.floor(core.getRealTime() * 1000) + math.floor(p.position.x * 13 + p.position.y * 7) + #fighters * 31)
    math.random(); math.random()

    local function pickCreatureEntry(pool, chosenIdx)
        local entry
        if randomMode > 1 or not chosenIdx or not pool[chosenIdx] or not pool[chosenIdx].id then
            local startIdx = (pool[1] and pool[1].id == nil) and 2 or 1
            entry = pool[math.random(startIdx, #pool)]
        else
            entry = pool[chosenIdx]
        end
        return entry or { id = 'skeleton', label = 'Skeleton', creature = true }
    end

    local function pickLoadout(baseSel)
        local wantCreature = cat.isCreature == true
        local creaturePool = roster
        if cat.isMixed or baseSel.randomAny then
            wantCreature = math.random() < 0.5
            creaturePool = sandboxMode and data.allCreatures or data.creatures.starter
        end
        if wantCreature then
            local picked = pickCreatureEntry(creaturePool, (cat.isCreature and not baseSel.randomAny) and baseSel.foe or nil)
            local ok, rec = pcall(types.Creature.record, picked.id)
            if not ok or not rec then
                ok, rec = pcall(types.Creature.record, 'skeleton')
            end
            return {
                isCreature = true,
                recordId = rec and rec.id or picked.id,
                label = picked.label or picked.id,
                fly = picked.fly == true,
            }
        end

        local tier, tierIndex, style, armor, matIdx, who
        if sandboxMode then
            tier, tierIndex = data.foeTier(baseSel)
            style = data.styles[baseSel.foeStyle] or data.styles[1]
            armor = data.armors[baseSel.foeArmor] or data.armors[1]
            matIdx = baseSel.foeMaterial
            local npcList = data.opponents
            who = (not cat.isMixed and not baseSel.randomAny and npcList[baseSel.foe]) or npcList[1]
            if randomMode > 1 or cat.isMixed or baseSel.randomAny then
                -- Randomize opponent face (skipping 'By level' at index 1), style, armor, material & tier!
                who = npcList[math.random(2, #npcList)]
                style = data.styles[math.random(1, #data.styles)]
                armor = data.armors[math.random(1, #data.armors)]
                matIdx = math.random(2, #data.materials + 1)
                local baseTier = tierIndex > 0 and tierIndex or math.random(1, #data.tiers)
                local rolledTier = math.max(1, math.min(#data.tiers, baseTier + math.random(-1, 1)))
                tierIndex = rolledTier
                tier = data.tiers[rolledTier]
            end
        else
            -- Limited Duel Arena sparring pool: Novice/Apprentice only, core styles, iron weapons, starter armor.
            local oppIdx = (not cat.isMixed and not baseSel.randomAny and data.duelOpponentIndices[baseSel.foe]) or data.duelOpponentIndices[1]
            tierIndex = data.duelTierIndices[baseSel.foeTier] or data.duelTierIndices[1]
            local styleIdx = data.duelStyleIndices[baseSel.foeStyle] or data.duelStyleIndices[1]
            local armorIdx = data.duelArmorIndices[baseSel.foeArmor] or data.duelArmorIndices[1]
            if randomMode > 1 or cat.isMixed or baseSel.randomAny then
                oppIdx = data.duelOpponentIndices[math.random(2, #data.duelOpponentIndices)]
                tierIndex = data.duelTierIndices[math.random(1, #data.duelTierIndices)]
                styleIdx = data.duelStyleIndices[math.random(1, #data.duelStyleIndices)]
                armorIdx = data.duelArmorIndices[math.random(1, #data.duelArmorIndices)]
            end
            who = data.opponents[oppIdx] or data.opponents[1]
            tier = data.tiers[tierIndex] or data.tiers[1]
            style = data.styles[styleIdx] or data.styles[1]
            armor = data.armors[armorIdx] or data.armors[1]
            matIdx = 2 -- Always 'iron' (starter sparring weapon)
        end
        local id, class = who.id, who.class
        if not id then
            id = data.tierOpponents[math.max(1, tierIndex)] or 'rostlogi'
            for _, o in ipairs(data.opponents) do if o.id == id then class = o.class end end
        end
        local record = recordFor(id, class) or recordFor('player')
        local gear = data.loadout(style, tierIndex > 0 and tierIndex or 1, armor, matIdx, sandboxMode and count == 1)
        if not sandboxMode and style.spells then
            gear.spells = data.novicePracticeSpells()
        end
        return {
            isCreature = false,
            record = record,
            tier = tier,
            style = style,
            armor = armor,
            gear = gear,
        }
    end

    local perEach = (randomMode == 2) or cat.isMixed or (s.randomAny == true)
    local sharedPick
    if not perEach then
        sharedPick = pickLoadout(s)
    end

    for i = 1, count do
        local pick = perEach and pickLoadout(s) or sharedPick
        local side = (i - (count + 1) / 2) * 140
        local spawnPos = p.position + ahead * distance + right * side
        local spawnYaw = yaw + math.pi
        if p.cell and isPitArena(p.cell.name) then
            -- Keep every opponent cleanly inside the sandy Velothi colosseum pit
            -- even if the player stands near a stone wall facing outward.
            local dx, dy = spawnPos.x - PIT_CENTER_X, spawnPos.y - PIT_CENTER_Y
            local r = math.sqrt(dx * dx + dy * dy)
            if r > PIT_MAX_RADIUS then
                local toCenter = util.vector3(PIT_CENTER_X - p.position.x, PIT_CENTER_Y - p.position.y, 0)
                local len = toCenter:length()
                local dir = len > 10 and (toCenter / len) or util.vector3(0, 1, 0)
                local perp = util.vector3(dir.y, -dir.x, 0)
                spawnPos = p.position + dir * math.min(distance, 420) + perp * side
                dx, dy = spawnPos.x - PIT_CENTER_X, spawnPos.y - PIT_CENTER_Y
                r = math.sqrt(dx * dx + dy * dy)
                if r > PIT_MAX_RADIUS then
                    local sScale = PIT_MAX_RADIUS / r
                    spawnPos = util.vector3(PIT_CENTER_X + dx * sScale, PIT_CENTER_Y + dy * sScale, PIT_SPAWN_Z)
                end
            end
            spawnPos = util.vector3(spawnPos.x, spawnPos.y, math.max(spawnPos.z, PIT_SPAWN_Z))
            spawnYaw = math.atan2(p.position.x - spawnPos.x, p.position.y - spawnPos.y)
        end

        if pick.isCreature then
            local okObj, object = pcall(world.createObject, pick.recordId)
            if okObj and object then
                local placePos = pick.fly and (spawnPos + util.vector3(0, 0, 110)) or spawnPos
                object:teleport(p.cell, placePos,
                    { onGround = not pick.fly, rotation = util.transform.rotateZ(spawnYaw) })
                fighters[#fighters + 1] = { object = object, attached = false, data = {
                    isCreature = true,
                    fights = s.behaviour == 1,
                    player = p,
                } }
                print(string.format('KINETIC_ARENA FIGHT [%d/%d] CREATURE %s (%s)',
                    i, count, tostring(pick.recordId), tostring(pick.label)))
            else
                print('KINETIC_ARENA failed to spawn creature ' .. tostring(pick.recordId))
            end
        else
            local record, tier, style, armor, gear = pick.record, pick.tier, pick.style, pick.armor, pick.gear
            local object = world.createObject(record.id)
            -- Their own weapons and armor go: the arena's loadout replaces them.
            for _, item in ipairs(types.Actor.inventory(object):getAll()) do
                if types.Weapon.objectIsInstance(item) or types.Armor.objectIsInstance(item) then item:remove() end
            end
            giveTo(object, gear.weapon)
            giveTo(object, gear.ammo, gear.ammoCount)
            giveTo(object, gear.shield)
            for _, piece in ipairs(gear.equip) do giveTo(object, piece) end
            if armor.key == 'none' then
                for _, piece in ipairs({ 'common_shirt_01', 'common_pants_01', 'common_shoes_01' }) do
                    pcall(giveTo, object, piece)
                end
            end
            object:teleport(p.cell, spawnPos,
                { onGround = true, rotation = util.transform.rotateZ(spawnYaw) })
            -- The fighter's script goes on once the body is in the cell: an actor
            -- that has a script before it enters the scene never gets the
            -- built-in ones (the combat handler that applies melee damage, the AI
            -- interface), as the old manual hub found.
            fighters[#fighters + 1] = { object = object, attached = false, data = {
                isCreature = false,
                tier = tier, style = style.key, skill = style.skill, armorSkill = armor.skill,
                weapon = gear.weapon, ammo = gear.ammo, equip = gear.equip, shield = gear.shield, spells = gear.spells,
                fights = s.behaviour == 1, player = p,
                skills = tier and data.skillsFor(tier, style, armor) or nil,
            } }
            print(string.format('KINETIC_ARENA FIGHT [%d/%d] %s | %s | %s | %s armor | weapon %s | shield %s | spells %s',
                i, count, record.id, tier and tier.label or 'own record', style.label, armor.label, tostring(gear.weapon),
                tostring(gear.shield), table.concat(gear.spells, ',')))
        end
    end
end

local function armPlayer(s)
    local p = player()
    if not p then return end
    if not sandboxMode then
        if not isInArena(p) then return end
        clearGivenGear(p)
        local choice = data.duelPracticeGear[s.practiceGear or 1] or data.duelPracticeGear[1]
        if choice.key == 'own' or not choice.styleIndex then
            p:sendEvent('KineticArenaPracticeGear', { own = true })
            print('KINETIC_ARENA PRACTICE you | own gear restored')
            return
        end
        local style = data.styles[choice.styleIndex] or data.styles[1]
        local gear = data.loadout(style, 1, data.armors[1], 2, false) -- Iron weapon / no armor
        if style.ammo then gear.ammoCount = 40 end
        if style.spells then gear.spells = data.novicePracticeSpells() end
        local function loan(id, count)
            if not id then return end
            local n = count or 1
            giveTo(p, id, n)
            given[#given + 1] = { id = id, count = n }
        end
        loan(gear.weapon)
        loan(gear.ammo, gear.ammoCount)
        loan(gear.shield)
        p:sendEvent('KineticArenaPracticeGear', {
            own = false,
            label = choice.label,
            style = style.key,
            skill = style.skill,
            weapon = gear.weapon,
            ammo = gear.ammo,
            shield = gear.shield,
            spells = gear.spells or {},
        })
        print(string.format('KINETIC_ARENA PRACTICE you | %s | weapon %s | shield %s | spells %s',
            choice.label, tostring(gear.weapon), tostring(gear.shield), table.concat(gear.spells or {}, ',')))
        return
    end

    clearGivenGear(p)
    local style = data.styles[s.style] or data.styles[1]
    local armor = data.armors[s.armor] or data.armors[1]
    local gear = data.loadout(style, s.tier, armor, s.material, true)
    local chosenMat = data.material(s.material, s.tier)
    local chosenEffect = data.enchantElementFor(chosenMat)
    if chosenEffect and style.type then
        local baseId = data.weaponId(style, 'steel') or gear.weapon
        local forged = enchantedWeaponFor(style, baseId, chosenEffect)
        if forged then gear.weapon = forged end
    end
    local tier = data.tiers[s.tier] or data.tiers[3]
    local spellMode = s.playerSpells or 1
    if spellMode == 1 then
        gear.spells = data.playerTestSpells(tier)
    elseif spellMode == 3 then
        gear.spells = {}
    end
    local function give(id, count)
        if not id then return end
        local n = count or 1
        giveTo(p, id, n)
        given[#given + 1] = { id = id, count = n }
    end
    give(gear.weapon)
    -- Always include enchanted backup weapons in sandbox inventory (Fire, Frost,
    -- Shock) matching your style (or a Flame Longsword if unarmed/mage) so you
    -- can fight normal-weapon-immune enemies like Daedra, Atronachs, and Ghosts.
    local backupStyle = style.type and style or data.styles[1]
    local backupBase = data.weaponId(backupStyle, 'steel') or gear.weapon
    local alreadyGiven = {}
    if gear.weapon then alreadyGiven[gear.weapon] = true end
    for _, eff in ipairs({ 'firedamage', 'frostdamage', 'shockdamage' }) do
        local enchWeapon = enchantedWeaponFor(backupStyle, backupBase, eff)
        if enchWeapon and not alreadyGiven[enchWeapon] then
            alreadyGiven[enchWeapon] = true
            give(enchWeapon)
        end
    end
    give(gear.ammo, gear.ammoCount)
    give(gear.shield)
    for _, piece in ipairs(gear.equip) do give(piece) end
    p:sendEvent('KineticArenaEquip', { tier = s.tier, style = style.key, armor = armor.key, weapon = gear.weapon,
        ammo = gear.ammo, shield = gear.shield, equip = gear.equip, spells = gear.spells })
    print(string.format('KINETIC_ARENA ARM you | %s | %s | %s armor | weapon %s | shield %s | spells %s',
        data.tiers[s.tier].label, style.label, armor.label, tostring(gear.weapon), tostring(gear.shield),
        table.concat(gear.spells, ',')))
end

return {
    engineHandlers = {
        onUpdate = function()
            local p = player()
            if not p then return end
            -- A dedicated arena launch starts inside KINETIC Duel Arena or the
            -- flat test floor: place the player cleanly and welcome/arm them in
            -- full sandbox mode. Regular Morrowind playthroughs stay completely
            -- untouched until the player clicks "Go to Duel Arena".
            if not placed and p.cell then
                placed = true
                if (sandboxMode or properMode) and not returnAnchor then
                    local cellName = p.cell.name
                    if cellName == DUEL_ARENA_CELL or cellName == FALLBACK_ARENA_CELL then
                        sandboxMode = true
                        currentStage = 1
                        p:teleport(p.cell, util.vector3(PIT_CENTER_X, -220, PIT_SPAWN_Z),
                            { onGround = true, rotation = util.transform.rotateZ(0) })
                        p:sendEvent('KineticArenaWelcome', {
                            sandbox = true,
                            proper = properMode,
                            autoOpenMenu = properMode,
                            stage = currentStage,
                        })
                    elseif cellName == SANDBOX_CELL then
                        sandboxMode = true
                        currentStage = 2
                        p:teleport(SANDBOX_CELL, util.vector3(0, 0, 64), { onGround = true })
                        p:sendEvent('KineticArenaWelcome', {
                            sandbox = true,
                            proper = properMode,
                            autoOpenMenu = properMode,
                            stage = currentStage,
                        })
                    elseif properMode then
                        sandboxMode = true
                        p:sendEvent('KineticArenaWelcome', {
                            sandbox = true,
                            proper = true,
                            autoOpenMenu = true,
                            stage = currentStage,
                        })
                    end
                end
            end
            notifyArenaState(p)
            for _, f in ipairs(fighters) do
                if not f.attached and f.object:isValid() and f.object.cell then
                    f.attached = true
                    f.object:addScript('kinetic_arena_fighter.lua', f.data)
                end
            end
            local now = core.getRealTime()
            if now >= statusAt then
                statusAt = now + 0.5
                local alive = 0
                for _, f in ipairs(fighters) do
                    if f.object:isValid() and not types.Actor.isDead(f.object) then alive = alive + 1 end
                end
                p:sendEvent('KineticArenaStatus', { alive = alive, total = #fighters })
            end
        end,
        onSave = function()
            local savedFighters = {}
            for _, f in ipairs(fighters) do
                if f.object and f.object:isValid() then
                    savedFighters[#savedFighters + 1] = {
                        object = f.object,
                        attached = f.attached == true,
                        data = f.data,
                    }
                end
            end
            return {
                placed = placed,
                sandboxMode = sandboxMode,
                properMode = properMode,
                currentStage = currentStage,
                returnAnchor = returnAnchor,
                entryInventory = entryInventory,
                given = given,
                fighters = savedFighters,
            }
        end,
        onLoad = function(saved)
            placed = saved and saved.placed or false
            if saved and saved.sandboxMode ~= nil then
                sandboxMode = saved.sandboxMode
            else
                sandboxMode = core.contentFiles.has('kinetic_arena_sandbox.omwscripts')
            end
            if saved and saved.properMode ~= nil then
                properMode = saved.properMode
            else
                properMode = core.contentFiles.has('kinetic_arena_proper.omwscripts')
            end
            currentStage = (saved and saved.currentStage) or 1
            returnAnchor = saved and saved.returnAnchor or nil
            entryInventory = saved and saved.entryInventory or nil
            given = saved and saved.given or {}
            fighters = {}
            if saved and saved.fighters then
                for _, f in ipairs(saved.fighters) do
                    if f.object and f.object:isValid() then
                        fighters[#fighters + 1] = {
                            object = f.object,
                            attached = f.attached == true,
                            data = f.data,
                        }
                    end
                end
            end
            lastReportedInArena = nil
        end,
    },
    eventHandlers = {
        KineticArenaFight = spawnFighters,
        KineticArenaArm = armPlayer,
        KineticArenaClear = clearFighters,
        KineticArenaToggle = toggleDuelArena,
        KineticArenaStage = function(stageIndex)
            local p = player()
            if p then teleportToStage(p, stageIndex) end
        end,
        KineticArenaSpeed = function(scale)
            if sandboxMode then world.setSimulationTimeScale(scale or 1) end
        end,
    },
}
