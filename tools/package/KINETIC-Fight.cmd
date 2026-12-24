@echo off
setlocal EnableExtensions
rem KINETIC fight: straight into a fight, with no menu and no save to load.
rem You start in Seyda Neen with the weapons in fight-start.txt and a price on
rem your head: the town's guards attack on sight and two more arrive in front
rem of you. Draw with F.
rem fight-start.txt is a list of console commands, one per line: edit it to
rem change the weapons, the skills, your health or how many guards come.
rem Nothing here touches your saves; the fight is gone when you quit unless you
rem save it yourself. Anything you add after the name goes to the game, e.g.
rem     KINETIC-Fight.cmd "--start=Balmora"
set "KINETIC=%~dp0"
rem KINETIC-Arena.cmd comes through here too: the flat test floor and the
rem arena add-on (data-arena) instead of Seyda Neen and fight-start.txt.
if defined KINETIC_ARENA (
    call "%KINETIC%KINETIC.cmd" "--start=OpenMW Ragdoll Test Floor" --skip-menu=1 --new-game=0 "--data=%KINETIC%data-arena" --content=ragdoll_test_area.omwaddon --content=kinetic_arena.omwscripts %*
) else (
    call "%KINETIC%KINETIC.cmd" "--start=Seyda Neen" --skip-menu=1 --new-game=0 "--script-run=%KINETIC%fight-start.txt" %*
)
