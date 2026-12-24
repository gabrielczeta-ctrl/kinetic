local menu = require('openmw.menu')
local testing = require('testing_util')

testing.setSetupGlobalTest(function()
    menu.newGame({ bypass = true })
    coroutine.yield()
end)

local function findSave(description)
    for directory, saves in pairs(menu.getAllSaves()) do
        for slotName, info in pairs(saves) do
            if info.description == description then
                return directory, slotName
            end
        end
    end
end

testing.registerMenuTest('DROP-01f save and load with dead body leaves one weapon', function()
    local description = 'drop 01f linked weapon round trip'
    while true do
        local staleDirectory, staleSlot = findSave(description)
        if not staleDirectory then break end
        menu.deleteGame(staleDirectory, staleSlot)
    end

    menu.newGame({ bypass = true })
    coroutine.yield()
    testing.runGlobalTest('DROP-01f prepare dead NPC with dropped weapon')

    menu.saveGame(description)
    coroutine.yield()
    local directory, slotName = findSave(description)
    testing.expect(directory ~= nil and slotName ~= nil, 'DROP-01f save was not listed')

    menu.loadGame(directory, slotName)
    coroutine.yield()
    testing.runGlobalTest('DROP-01f verify one weapon after load')

    menu.deleteGame(directory, slotName)
    local remainingDirectory = findSave(description)
    testing.expectEqual(remainingDirectory, nil, 'DROP-01f test save was not deleted')
end)

return {
    engineHandlers = { onFrame = testing.makeUpdateMenu() },
    eventHandlers = testing.menuEventHandlers,
}
