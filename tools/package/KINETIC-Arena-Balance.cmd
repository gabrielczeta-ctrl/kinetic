@echo off
setlocal EnableExtensions
rem KINETIC arena with the new balance controller (Balance V3, 26-27 Nov,
rem docs\ragdoll\BALANCE-V3-DESIGN.md). The same arena and the same switches
rem as KINETIC-Arena.cmd, plus BALANCE_V3 below. Each stage includes the ones
rem before it. Stages 5 and 6 were stopped on the bench and stay off unless
rem named in BALANCE_V3_TRY.
rem
rem   1 logs only: the controller watches every body and writes RAGDOLL_BAL3
rem     lines (where the weight is heading, stance width, crossed feet, which
rem     foot it would step and where).
rem   2 each arm has one owner at a time (the axe arm is no longer swung by a
rem     stagger); the shield box is the one measured at the build (0:03); a
rem     knockdown on an upright guard first lets his catch step land.
rem   3 the guards' steps after a blow and at rest come from the controller:
rem     the unloaded foot steps, the landing follows the weight and lands on
rem     contact, a narrow or crossed stance is stepped back out to width
rem     (0:16.9, 0:26.6, 1:19.7, 1:21.9). A knockdown now really goes down
rem     (nothing holds him up any more) and gets up as before; a body no step
rem     can catch goes to the knee/hand stumble catch, then falls.
rem   4 the guards' capsule follows their body (no more capsule drifting off
rem     or snapping back; no stumble walk); the AI only asks for a speed.
rem     Guards close in on you faster once you stop.
rem   5 (stopped) push from the real impulse: heavy head and weapon-arm blows
rem     tipped the whole body like a plank. Try it with BALANCE_V3_TRY=5.
rem   6 (stopped) fighting stance and footwork: bladed stance, shield foot
rem     forward, step-and-drag, the legs always carry the body. It looked
rem     right in the scripted fight, but heavy chest blows sometimes felled
rem     him without a knockdown roll. Try it with BALANCE_V3_TRY=6.
rem   7 you get the stage 3 steps too: hit while walking or standing, your
rem     feet catch you; your capsule follows your body only during a
rem     reaction (BAL7_CAPSULE: 0 = as before, 1 = during reactions,
rem     2 = always). A knockdown roll on you now really puts you down.
rem
rem To play a lower stage, set BALANCE_V3 to it (0 = the game as before).
rem To try a stopped stage, add e.g.:  set "OPENMW_RAGDOLL_BALANCE_V3_TRY=6"
rem The game's log is kept in config\logs as with the arena.
rem
rem Motion recorder (27 Nov, docs\ragdoll\MOVEMENT-TARGET.html): every body's
rem pelvis, head, feet and contacts every physics step, written to
rem config\logs\motion_YYYYMMDD_HHMMSS.csv (about 2-3 MB a minute). It changes
rem nothing in the game. Turn it off with: set "OPENMW_RAGDOLL_MOTION_RECORD=0"
if not exist "%~dp0config\logs" mkdir "%~dp0config\logs"
set "OPENMW_RAGDOLL_MOTION_RECORD=%~dp0config\logs"
set "OPENMW_RAGDOLL_BALANCE_V3=7"
rem set "OPENMW_RAGDOLL_BALANCE_V3_TRY=6"
rem set "OPENMW_RAGDOLL_BAL7_CAPSULE=2"
rem
rem Where (28 Nov): the flat arena floor, or real uneven ground with the same
rem arena menu (F8 sets up the opponents and spawns them in front of you; on
rem real ground "Can't die" and FIGHT work as on the floor). Press a key, or
rem wait 10 s for the floor. A first argument 1-4 skips the question.
set "WHERE=%~1"
if defined WHERE goto have_where
echo.
echo   Where do you want to fight?
echo   1  the flat arena floor
echo   2  Balmora hillside  (a steady slope with ledges)
echo   3  Balmora stairs and streets
echo   4  Seyda Neen shore  (rocks and sand)
echo.
choice /c 1234 /n /t 10 /d 1 /m "[1-4, 10 s = 1] "
set "WHERE=%ERRORLEVEL%"
:have_where
set "POS="
if "%WHERE%"=="2" (set "POS=-17000 -11100 700 0" & set "CELL=Balmora")
if "%WHERE%"=="3" (set "POS=-23760 -10550 960 0" & set "CELL=Balmora")
if "%WHERE%"=="4" (set "POS=-10650 -71150 200 0" & set "CELL=Seyda Neen")
if not defined POS (
    call "%~dp0KINETIC-Arena.cmd" 1
    goto keep_log
)
rem Real ground: the same switches as KINETIC-Fight-Reactions.cmd (copied 28 Nov),
rem the arena's add-on and menu, started in %CELL% and moved to the spot.
set "OPENMW_RAGDOLL_RXN2_STEP_NEED=20,60"
set "OPENMW_RAGDOLL_RXN2_PELVIS_HOLD=1.2"
set "OPENMW_RAGDOLL_RXN2_ARMS_TIER=1"
set "OPENMW_RAGDOLL_RXN2_POISE_DEBT=1,0.5"
set "OPENMW_RAGDOLL_REACTION_V2_TUNE=,0.275"
set "OPENMW_RAGDOLL_RXN2_GUARD_FLING=0.8"
set "OPENMW_RAGDOLL_RXN2_GUARD_PUSH=0.5,0.5"
set "OPENMW_RAGDOLL_RXN2_GUARD_TIER=2,1"
set "OPENMW_RAGDOLL_RXN2_NO_STUMBLE_WALK=1"
set "OPENMW_RAGDOLL_SOFT_ROOT_ARM_FORCE_TO_CHEST=1"
set "OPENMW_RAGDOLL_DUEL_PATH_NEAR=200,1.5,1.0,64,0.5"
set "OPENMW_RAGDOLL_RXN2_HOLD_CAPSULE=1,0,0,1"
set "OPENMW_RAGDOLL_LEGS_LEAD_COMBAT=1,0.6,280,60,30,1,1.5"
set "OPENMW_RAGDOLL_COMBAT_GROUNDING=1,0.3,-200,24"
set "OPENMW_RAGDOLL_SPELL_BLOW=1200,30000"
set "OPENMW_RAGDOLL_SPELL_HAND=1"
set "OPENMW_RAGDOLL_SPELL_SPOIL=2"
set "OPENMW_RAGDOLL_SPELL_DOWN=1"
set "OPENMW_RAGDOLL_SPELL_TOUCH=20"
set "OPENMW_RAGDOLL_SPELL_SHIELD=1"
set "KINETIC_ARENA=1"
(echo player-^>position %POS%)> "%~dp0config\terrain-start.txt"
call "%~dp0KINETIC.cmd" "--start=%CELL%" --skip-menu=1 --new-game=0 "--data=%~dp0data-arena" --content=ragdoll_test_area.omwaddon --content=kinetic_arena.omwscripts --content=kinetic_arena_sandbox.omwscripts "--script-run=%~dp0config\terrain-start.txt"
:keep_log
set "KINETIC_EXIT=%ERRORLEVEL%"
if exist "%~dp0config\openmw.log" (
    for /f %%t in ('powershell -NoProfile -Command "Get-Date -Format yyyyMMdd_HHmmss"') do copy /y "%~dp0config\openmw.log" "%~dp0config\logs\openmw_%%t.log" >nul
)
exit /b %KINETIC_EXIT%
