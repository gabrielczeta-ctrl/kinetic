@echo off
setlocal EnableExtensions
rem KINETIC fight with the stumble catch on: the same start as KINETIC-Fight.cmd.
rem The stumble catch is built but off by default (11-25): a staggering body
rem goes down on a knee or a hand and pushes itself up instead of falling. It
rem completes on standing bodies and misses about half the time on moving ones
rem (the body dips and rises again; a miss does not make it fall). A vanilla
rem knockdown just over its threshold becomes a catch too.
rem This launcher is for looking at it; a play value belongs in the engine's
rem play defaults, not here.
set "OPENMW_RAGDOLL_STUMBLE_CATCH=1"
call "%~dp0KINETIC-Fight.cmd" %*
