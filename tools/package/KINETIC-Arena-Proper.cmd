@echo off
setlocal EnableExtensions
rem KINETIC Arena Proper: launches straight into the KINETIC Duel Arena without
rem the Bethesda/Morrowind intro movies, main menu, or character creation, and
rem opens the Kinetic Arena command interface immediately.
rem
rem Everything (arena stage switcher, matchup presets, opponents & creatures,
rem your loadout/speed/acrobatics, and live physics switches) is controlled
rem right inside the in-game menu (press F8 anytime to reopen).
rem Nothing here touches your Morrowind saves.
set "KINETIC=%~dp0"
set "KINETIC_ARENA=1"
set "OPENMW_RAGDOLL_BALANCE_V3=7"
if not exist "%KINETIC%config\logs" mkdir "%KINETIC%config\logs"
set "OPENMW_RAGDOLL_MOTION_RECORD=%KINETIC%config\logs"
call "%KINETIC%KINETIC.cmd" "--start=KINETIC Duel Arena" --skip-menu=1 --new-game=0 "--data=%KINETIC%data-arena" --content=ragdoll_test_area.omwaddon --content=kinetic_arena.omwscripts --content=kinetic_arena_sandbox.omwscripts --content=kinetic_arena_proper.omwscripts %*
set "KINETIC_EXIT=%ERRORLEVEL%"
rem Keep a timestamped copy of openmw.log whenever config\logs exists.
if exist "%KINETIC%config\logs" if exist "%KINETIC%config\openmw.log" (
    for /f %%t in ('powershell -NoProfile -Command "Get-Date -Format yyyyMMdd_HHmmss"') do copy /y "%KINETIC%config\openmw.log" "%KINETIC%config\logs\openmw_%%t.log" >nul
)
exit /b %KINETIC_EXIT%
