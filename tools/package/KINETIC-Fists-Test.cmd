@echo off
setlocal EnableExtensions
rem KINETIC fists test: hand-to-hand cause 1 (docs/ragdoll/HAND-TO-HAND-REVIEW.md),
rem "a punch hardly moves the body it hits".
rem   K2_PUNCH_MASS=2.6,0.7,1: a landed punch carries 2.6 kg at full control
rem   (0.7 of it at none, as today) AND the body riding into it (press 1), as
rem   weapons already do. Today press is 0: a punch carries 1.8-2.6 kg, a body
rem   blow never staggers (whole-body dv 10-36 u/s), only head hits do.
rem   The registry's trial (24 Nov): with press the punch carried 5.6-7.4 kg,
rem   moved the head 840-1010 u/s and knocked the dummy down.
rem Everything else is as KINETIC-Fight-Reactions.cmd (its reaction and
rem guard-movement switches). You start in Seyda Neen unarmed, hand-to-hand 100,
rem with no bounty: draw your fists with F and punch a townsperson; they fight
rem back with their fists. Compare with KINETIC-Fight-Reactions.cmd (press off).
rem The game's log is kept in config\logs\ (openmw_YYYYMMDD_HHMMSS.log).
set "KINETIC=%~dp0"
set "OPENMW_RAGDOLL_K2_PUNCH_MASS=2.6,0.7,1"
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
call "%KINETIC%KINETIC.cmd" "--start=Seyda Neen" --skip-menu=1 --new-game=0 "--script-run=%KINETIC%fists-start.txt" %*
set "KINETIC_EXIT=%ERRORLEVEL%"
if exist "%KINETIC%config\openmw.log" (
    if not exist "%KINETIC%config\logs" mkdir "%KINETIC%config\logs"
    for /f %%t in ('powershell -NoProfile -Command "Get-Date -Format yyyyMMdd_HHmmss"') do copy /y "%KINETIC%config\openmw.log" "%KINETIC%config\logs\openmw_%%t.log" >nul
)
exit /b %KINETIC_EXIT%
