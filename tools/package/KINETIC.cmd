@echo off
setlocal EnableExtensions
rem KINETIC - physical combat for Morrowind (OpenMW).
rem
rem Mods work identically to normal OpenMW:
rem   - Reads Documents\My Games\OpenMW\openmw.cfg natively in C++ (OpenMW Launcher,
rem     Mod Organizer 2, MOMW/umo, Portmod, or hand-edited) with no command-line
rem     length limit and full support for data=, data-local=, fallback-archive=,
rem     content=, groundcover=, fallback=, encoding=, and chained config=.
rem   - You can also launch openmw.exe directly (e.g. from MO2 or OpenMW Launcher):
rem     KINETIC's ragdoll physics, settings, and scripts activate automatically.
rem   - Want a KINETIC-only mod list without editing Documents\My Games\OpenMW?
rem     Put an openmw.cfg in config\ (add "replace=config" or "replace=content" at
rem     the top to ignore your normal OpenMW mod list).
rem   - Settings overrides, logs, and saves stay in this folder (config\, userdata\)
rem     when launched via KINETIC.cmd so 0.52 saves never touch 0.50/0.51 saves.
set "KINETIC=%~dp0"
if not exist "%KINETIC%config" mkdir "%KINETIC%config"
if not exist "%KINETIC%userdata" mkdir "%KINETIC%userdata"

rem Keep KINETIC's in-game switch/tuning files alongside this portable folder
rem (direct openmw.exe launches store them in user-data automatically).
if not defined OPENMW_KINETIC_SWITCHES set "OPENMW_KINETIC_SWITCHES=%KINETIC%kinetic-switches.cfg"

rem Check whether a standard OpenMW configuration already defines content=
rem (either portable config\openmw.cfg or Documents\My Games\OpenMW\openmw.cfg).
set "FALLBACK_ARGS="
powershell -NoProfile -Command "$docs = Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'My Games\OpenMW\openmw.cfg'; foreach ($c in @((Join-Path $env:KINETIC 'config\openmw.cfg'), $docs)) { if ((Test-Path -LiteralPath $c -PathType Leaf) -and (Select-String -LiteralPath $c -Pattern '^\s*(content|config)\s*=' -Quiet)) { exit 0 } }; exit 1"
if not errorlevel 1 goto check_portable_data

rem No OpenMW setup found yet: locate Morrowind's "Data Files" once so first-time
rem players can jump straight in without running OpenMW Launcher first.
set "MWDATA="
if exist "%KINETIC%morrowind-data.txt" set /p MWDATA=<"%KINETIC%morrowind-data.txt"
if defined MWDATA if exist "%MWDATA%\Morrowind.esm" goto make_fallback
set "MWDATA="
for %%d in (
    "C:\Program Files (x86)\Steam\steamapps\common\Morrowind\Data Files"
    "C:\Program Files\Steam\steamapps\common\Morrowind\Data Files"
    "C:\GOG Games\Morrowind\Data Files"
    "C:\Program Files (x86)\GOG Galaxy\Games\Morrowind\Data Files"
    "C:\Program Files (x86)\Bethesda Softworks\Morrowind\Data Files"
) do (
    if not defined MWDATA if exist "%%~d\Morrowind.esm" set "MWDATA=%%~d"
)
if defined MWDATA if exist "%MWDATA%\Morrowind.esm" (
    > "%KINETIC%morrowind-data.txt" echo %MWDATA%
    goto make_fallback
)
:ask
echo No OpenMW setup found in Documents\My Games\OpenMW\openmw.cfg.
echo Where is Morrowind's "Data Files" folder? (the one with Morrowind.esm)
echo Example: C:\Program Files (x86)\Steam\steamapps\common\Morrowind\Data Files
set /p MWDATA=Path: 
set "MWDATA=%MWDATA:"=%"
if not exist "%MWDATA%\Morrowind.esm" (
    echo Morrowind.esm was not found in "%MWDATA%".
    pause
    exit /b 1
)
> "%KINETIC%morrowind-data.txt" echo %MWDATA%
:make_fallback
set FALLBACK_ARGS="--data=%MWDATA%" --fallback-archive=Morrowind.bsa --content=Morrowind.esm
if exist "%MWDATA%\Tribunal.esm" set FALLBACK_ARGS=%FALLBACK_ARGS% --fallback-archive=Tribunal.bsa --content=Tribunal.esm
if exist "%MWDATA%\Bloodmoon.esm" set FALLBACK_ARGS=%FALLBACK_ARGS% --fallback-archive=Bloodmoon.bsa --content=Bloodmoon.esm

:check_portable_data
rem If the player placed loose files in userdata\data, mount it alongside
rem Documents\My Games\OpenMW\data (standard data-local).
set "PORTABLE_DATA="
if exist "%KINETIC%userdata\data" set PORTABLE_DATA="--data=%KINETIC%userdata\data"

rem A development package (package-kinetic.ps1 -Record) records each session like the
rem hub: recordings.txt names the folder; B bookmarks a moment with a note.
set "RECORDING="
if not exist "%KINETIC%recordings.txt" goto launch
set /p RECORDINGS=<"%KINETIC%recordings.txt"
for /f %%t in ('powershell -NoProfile -Command "[DateTime]::UtcNow.ToString('yyyyMMddTHHmmssfffZ')"') do set "STAMP=%%t"
set "RECORDING=%RECORDINGS%\runtime-GAME-manual-playthrough-%STAMP%"
set "OPENMW_MANUAL_DIAGNOSTICS=%RECORDING%\manual-recording"
set OPENMW_RAGDOLL_FOOTFALL_TRACE=1
set OPENMW_RAGDOLL_CORPSE_TRACE=1
set OPENMW_RAGDOLL_DAMAGE_TRACE=1
set OPENMW_RAGDOLL_SWING_TRACE=1
rem The hub's traces too (Run-Game-MotionBricks.cmd): arms, blows, the held fists.
set OPENMW_RAGDOLL_ARM_TRACE=1
set OPENMW_RAGDOLL_K2_BLOW_TRACE=1
set OPENMW_RAGDOLL_HSC_TRACE=1
echo Recording: %RECORDING%
echo B bookmarks a moment and opens a note box.

:launch
rem No --replace=config / --replace=content / --replace=fallback-archive:
rem OpenMW natively chains local openmw.cfg -> Documents\My Games\OpenMW\openmw.cfg
rem -> config\openmw.cfg, then auto-loads ragdoll\ and KINETIC's scripts.
"%KINETIC%openmw.exe" "--config=%KINETIC%config" "--user-data=%KINETIC%userdata" %FALLBACK_ARGS% %PORTABLE_DATA% %*
set "EXITCODE=%errorlevel%"
rem openmw.log is rewritten on every launch: the recording keeps its own copy.
if defined RECORDING copy /y "%KINETIC%config\openmw.log" "%RECORDING%\openmw.log" >nul
if %EXITCODE% geq 1 pause
exit /b %EXITCODE%
