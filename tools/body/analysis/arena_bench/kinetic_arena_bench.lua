-- Arena movement bench (not packaged, 27 Nov): two default opponents, endless, the player
-- standing in the arena (health refills), for KINETIC_BENCH_SECONDS of fighting; then quits.
-- Run by tools/body/analysis/arena_bench.ps1 with OPENMW_RAGDOLL_MOTION_RECORD on, so the
-- movement scorecard (motion_metrics.py) can compare builds on the same fight.
local core = require('openmw.core')
local world = require('openmw.world')
local data = require('kinetic_arena_data')

local SECONDS = 95
local start
local fought, quit = false, false
return {
    engineHandlers = {
        onUpdate = function()
            local p = world.players[1]
            if not p then return end
            start = start or core.getRealTime()
            local t = core.getRealTime() - start
            if not fought and t >= 4 then
                fought = true
                local s = data.defaults()
                s.count = 2
                core.sendGlobalEvent('KineticArenaFight', s)
                print('ARENA_BENCH fight started')
            end
            if not quit and t >= 4 + SECONDS then
                quit = true
                print('ARENA_BENCH done')
                core.quit()
            end
        end,
    },
}
