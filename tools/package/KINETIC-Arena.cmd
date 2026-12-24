@echo off
setlocal EnableExtensions
rem KINETIC Arena: jumps straight into the Velothi Colosseum Duel Arena without
rem intros or the main menu, and opens the F8 arena command menu immediately
rem (stage switcher, matchup presets, opponents & creatures, loadouts, and live
rem physics switches). Nothing here touches your Morrowind saves.
set "KINETIC=%~dp0"
set "KINETIC_ARENA=1"
call "%KINETIC%KINETIC.cmd" "--start=KINETIC Duel Arena" --skip-menu=1 --new-game=0 "--data=%KINETIC%data-arena" --content=ragdoll_test_area.omwaddon --content=kinetic_arena.omwscripts --content=kinetic_arena_sandbox.omwscripts --content=kinetic_arena_proper.omwscripts %*
set "KINETIC_EXIT=%ERRORLEVEL%"
rem A folder with config\logs (development) keeps every session's log; players'
rem folders stay clean.
if exist "%KINETIC%config\logs" if exist "%KINETIC%config\openmw.log" (
    for /f %%t in ('powershell -NoProfile -Command "Get-Date -Format yyyyMMdd_HHmmss"') do copy /y "%KINETIC%config\openmw.log" "%KINETIC%config\logs\openmw_%%t.log" >nul
)
exit /b %KINETIC_EXIT%
