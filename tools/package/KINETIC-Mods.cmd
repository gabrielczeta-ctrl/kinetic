@echo off
setlocal EnableExtensions
rem KINETIC mods work identically to normal OpenMW (Documents\My Games\OpenMW\openmw.cfg).
rem   - Double-click this file to view/open your active openmw.cfg.
rem   - Drop any custom openmw.cfg (or folder containing openmw.cfg) onto this file
rem     to launch KINETIC with that exact OpenMW config profile.
set "KINETIC=%~dp0"
if not "%~1"=="" goto custom_cfg

powershell -NoProfile -Command ^
    "$userCfg = Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'My Games\OpenMW\openmw.cfg'; " ^
    "$localCfg = Join-Path $env:KINETIC 'config\openmw.cfg'; " ^
    "Write-Host ''; " ^
    "Write-Host 'KINETIC loads mods identically to normal OpenMW:'; " ^
    "Write-Host ('  1. Standard OpenMW config: ' + $userCfg); " ^
    "Write-Host '     (Managed by OpenMW Launcher, Mod Organizer 2, MOMW/umo, Portmod, or Notepad.)'; " ^
    "Write-Host ('  2. Optional KINETIC-only override: ' + $localCfg); " ^
    "Write-Host '     (Add replace=config or replace=content at the top to isolate from normal OpenMW.)'; " ^
    "Write-Host '  3. Direct openmw.exe launch (e.g. from MO2 or OpenMW Launcher) activates KINETIC automatically.'; " ^
    "Write-Host ''; " ^
    "Write-Host 'No importing or mods.cfg is needed anymore.'; " ^
    "Write-Host ''; " ^
    "if (Test-Path -LiteralPath $userCfg -PathType Leaf) { Write-Host ('Opening ' + $userCfg + ' in Notepad...'); Start-Process notepad.exe -ArgumentList ('\"' + $userCfg + '\"') } " ^
    "else { Write-Host ('No ' + $userCfg + ' exists yet. Run OpenMW Launcher, MO2, or KINETIC.cmd first.') }"
pause
exit /b 0

:custom_cfg
set "TARGET=%~f1"
if exist "%TARGET%\openmw.cfg" (
    set "CFG_DIR=%TARGET%"
) else (
    set "CFG_DIR=%~dp1"
)
if "%CFG_DIR:~-1%"=="\" set "CFG_DIR=%CFG_DIR:~0,-1%"
echo Launching KINETIC with OpenMW config folder: "%CFG_DIR%"
if not exist "%KINETIC%userdata" mkdir "%KINETIC%userdata"
"%KINETIC%openmw.exe" --replace=config "--config=%CFG_DIR%" "--user-data=%KINETIC%userdata"
set "EXITCODE=%errorlevel%"
if %EXITCODE% geq 1 pause
exit /b %EXITCODE%
