<#
Launches a KINETIC package for a short while and reads its log: does it start,
load a cell with powered bodies in it and keep running without errors.

usage: powershell -File tools/smoke-kinetic.ps1 -Package dist\KINETIC-... [-Seconds 45] [-Start Balmora]
                                               [-MorrowindData "...\Data Files"] [-Sound] [-ScriptRun file]

It plays on a throwaway profile in build\smoke, not the package's own saves and
settings, in a small window with the sound off. It says nothing about how the
game feels: that takes playing it.
#>
param(
    [Parameter(Mandatory = $true)]
    [string]$Package,
    [ValidateRange(10, 600)]
    [int]$Seconds = 45,
    # The cell the game starts in (no menu, no character creation).
    [string]$Start = 'Balmora',
    # Default: the package's morrowind-data.txt.
    [string]$MorrowindData = '',
    # A file of console commands run once the game is up (--script-run), e.g.
    # tools\packageight-start.txt to try the fight launcher's start.
    [string]$ScriptRun = '',
    # The full arena (the sandbox marker), as KINETIC-Arena.cmd starts it.
    [switch]$Arena,
    [switch]$Sound
)
$ErrorActionPreference = 'Stop'
$source = Split-Path -Parent $PSScriptRoot
$package = (Resolve-Path -LiteralPath $Package).Path
$engine = Join-Path $package 'openmw.exe'
if (!(Test-Path -LiteralPath $engine)) { throw "No openmw.exe in $package" }
if (!$MorrowindData) {
    $known = Join-Path $package 'morrowind-data.txt'
    if (Test-Path -LiteralPath $known) { $MorrowindData = (Get-Content -LiteralPath $known -TotalCount 1).Trim() }
}
if (!$MorrowindData -or !(Test-Path -LiteralPath (Join-Path $MorrowindData 'Morrowind.esm'))) {
    throw 'Morrowind''s Data Files were not found: pass -MorrowindData.'
}
# Never beside a game the player has open. A bench's game (the test engine in
# build\overnight\testpkg*) is not the player's and may run alongside.
$benchCopies = Join-Path $source 'build\overnight\testpkg*'
if (Get-Process openmw -ErrorAction SilentlyContinue | Where-Object { $_.Path -notlike $benchCopies }) {
    throw 'An openmw.exe is already running. Close it first.'
}

$smoke = Join-Path $source 'build\smoke'
if (Test-Path -LiteralPath $smoke) { Remove-Item -LiteralPath $smoke -Recurse -Force }
$config = Join-Path $smoke 'config'
$userData = Join-Path $smoke 'userdata'
New-Item -ItemType Directory -Force -Path $config, $userData | Out-Null
$settings = "[Video]`r`nresolution x = 1024`r`nresolution y = 576`r`nwindow mode = 2`r`n`r`n[Game]`r`nenable passive ragdolls = true`r`n"
[IO.File]::WriteAllText((Join-Path $config 'settings.cfg'), $settings, [Text.UTF8Encoding]::new($false))

# As KINETIC.cmd sets them.
$env:OPENMW_RAGDOLL_SETTINGS = Join-Path $package 'ragdoll\ragdoll.cfg'
$env:OPENMW_RAGDOLL_ACTIVE_BODY = Join-Path $package 'ragdoll\active-body.cfg'
$env:OPENMW_KINETIC_SWITCHES = Join-Path $smoke 'kinetic-switches.cfg'

$arguments = @('--replace=config', "--config=`"$config`"", '--replace=user-data', "--user-data=`"$userData`"",
    "--data-local=`"$(Join-Path $userData 'data')`"", "--resources=`"$(Join-Path $package 'resources')`"",
    '--replace=content', '--replace=fallback-archive', "--data=`"$MorrowindData`"",
    '--fallback-archive=Morrowind.bsa', '--content=Morrowind.esm')
foreach ($expansion in @('Tribunal', 'Bloodmoon')) {
    if (Test-Path -LiteralPath (Join-Path $MorrowindData "$expansion.esm")) {
        $arguments += @("--fallback-archive=$expansion.bsa", "--content=$expansion.esm")
    }
}
$arguments += @("--data=`"$(Join-Path $package 'data')`"", '--content=kinetic.omwscripts',
    "--start=`"$Start`"", '--skip-menu=1', '--new-game=0')
# The arena add-on is opt-in: only load it when -Arena is passed.
if ($Arena) {
    $arguments += @("--data=`"$(Join-Path $package 'data-arena')`"", '--content=ragdoll_test_area.omwaddon',
        '--content=kinetic_arena.omwscripts', '--content=kinetic_arena_sandbox.omwscripts')
}
if (!$Sound) { $arguments += '--no-sound=1' }
if ($ScriptRun) { $arguments += "--script-run=`"$((Resolve-Path -LiteralPath $ScriptRun).Path)`"" }

$process = Start-Process -FilePath $engine -ArgumentList $arguments -WorkingDirectory $package -PassThru
$exited = $process.WaitForExit($Seconds * 1000)
$exitCode = if ($exited) { $process.ExitCode } else { $null }
if (!$exited) {
    # The engine and the crash monitor it starts beside itself.
    & taskkill /PID $process.Id /T /F | Out-Null
}

$log = Join-Path $config 'openmw.log'
if (!(Test-Path -LiteralPath $log)) { throw "The engine wrote no log ($log)." }
$lines = Get-Content -LiteralPath $log
# A record's own field named error= (RAGDOLL_BODY_BLOCKED's root error) is a
# number, not an error.
$errors = @($lines | Where-Object { ($_ -replace '\berror=', 'err=') -match '(?i)\berror\b|fatal|exception|assert' -and $_ -notmatch 'RAGDOLL_TUNING_WARNING' })
$lua = @($lines | Where-Object { $_ -match '(?i)lua error|\[string|stack traceback' })
$failed = @($lines | Where-Object { $_ -match 'RAGDOLL_POWERED_CONTROL_FAILED|failPoweredControl' })
$ragdoll = @($lines | Where-Object { $_ -match 'RAGDOLL_|ragdoll' })
Write-Output ("Ran {0} s: {1}" -f $Seconds, $(if ($exited) { "the engine EXITED early with code $exitCode" } else { 'still running when stopped' }))
Write-Output ("Log: {0} lines, {1} error lines, {2} Lua error lines, {3} powered-control failures, {4} ragdoll lines" -f `
        $lines.Count, $errors.Count, $lua.Count, $failed.Count, $ragdoll.Count)
$errors | Select-Object -First 15 | ForEach-Object { Write-Output "  ERROR  $_" }
$lua | Select-Object -First 10 | ForEach-Object { Write-Output "  LUA    $_" }
Write-Output "Full log: $log"
if ($exited -or $errors.Count -gt 0 -or $lua.Count -gt 0) { exit 1 }
