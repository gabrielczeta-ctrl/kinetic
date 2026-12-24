<#
Runs KINETIC's scripted in-game suites (scripts/data/integration_tests) and
prints pass / fail per case.

usage: powershell -File tools/test-kinetic.ps1 [-Suite test_ragdoll] [-Filter "lua pattern || other"]
           [-Engine path\openmw.exe] [-TimeoutSeconds 600] [-List] [-Keep]

The engine must be built with OPENMW_RAGDOLL_TEST_LUA=ON (it registers
openmw.ragdolltest). Run it from a copy of the engine (tools/package-kinetic.ps1
-Out <folder>), not from build\Release: a running game locks the executable
that later builds have to replace. The game window opens and plays by itself.

-Filter is a Lua pattern matched against case names; several are joined with
' || '. Escape Lua magic characters: 'DUEL%-A01', not 'DUEL-A01'. Tunables pass through the environment, e.g.
  $env:OPENMW_RAGDOLL_STUMBLE_CATCH = '1'; tools\test-kinetic.ps1 -Suite test_ragdoll -Filter 'fallen actor'
-TimeoutSeconds kills the game after that much real time (the whole suite run).
Raw logs go to a work folder that is deleted afterwards unless -Keep.
#>
param(
    [string]$Suite = '',
    [string]$Filter = '',
    [string]$Engine = '',
    [string]$MorrowindData = 'C:\Program Files (x86)\Steam\steamapps\common\Morrowind\Data Files',
    [int]$TimeoutSeconds = 600,
    [string]$WorkDir = '',
    [switch]$List,
    [switch]$Keep,
    # The game's own settings (playdefaults.cpp: soft root, stagger plan, hit
    # reactions, powered player and NPCs...). integration_tests.py turns them
    # off unless OPENMW_RAGDOLL_PLAY_DEFAULTS is set, which runs a body that
    # players never see and logs none of the RAGDOLL_ play events (found
    # 24 Nov: a stumble-catch trial logged no catch, fall or topple line).
    # -CodeFallbacks keeps the suites' historic setting.
    [switch]$CodeFallbacks,
    # Uncompressed player-diagnostics budget per suite run; the runner kills
    # the game when it is spent (the default 128 cut a 6-case push run).
    [int]$DiagnosticMiB = 512
)
$ErrorActionPreference = 'Stop'
if (!$CodeFallbacks -and !$env:OPENMW_RAGDOLL_PLAY_DEFAULTS) { $env:OPENMW_RAGDOLL_PLAY_DEFAULTS = '1' }
$source = Split-Path -Parent $PSScriptRoot
$suites = Join-Path $source 'scripts\data\integration_tests'
if (!$Engine) { $Engine = Join-Path $source 'build\overnight\testpkg\openmw.exe' }
if (!(Test-Path $Engine)) { throw "Engine not found: $Engine (package one with tools\package-kinetic.ps1 -Out <folder>)" }
if (!(Test-Path (Join-Path $MorrowindData 'Morrowind.esm'))) { throw "Morrowind data not found: $MorrowindData" }
if (!$WorkDir) { $WorkDir = Join-Path $env:TEMP ('kinetic-tests-' + [guid]::NewGuid().ToString('N').Substring(0, 8)) }

$names = if ($Suite) { @($Suite) } else {
    Get-ChildItem $suites -Directory | Where-Object { Test-Path (Join-Path $_.FullName 'openmw.cfg') } |
        ForEach-Object Name
}
# The engine copy's own openmw.cfg is read first; the suites' configs name the
# content files but not Morrowind's archives, which the installed game's
# openmw.cfg would. Add them to the copy (never to build\Release).
$engineCfg = Join-Path (Split-Path -Parent $Engine) 'openmw.cfg'
if ((Test-Path $engineCfg) -and !(Select-String -Path $engineCfg -Pattern '^fallback-archive=' -Quiet)) {
    Add-Content -Path $engineCfg -Encoding ascii -Value "`r`nfallback-archive=Morrowind.bsa`r`nfallback-archive=Tribunal.bsa`r`nfallback-archive=Bloodmoon.bsa"
}
# The suites load ragdoll_test_area.omwaddon and ragdoll_manual.omwscripts from here.
$argsList = @((Join-Path $source 'scripts\integration_tests.py'), '--omw', $Engine, '--workdir', $WorkDir,
    '--data', $MorrowindData, '--data', (Join-Path $source 'scripts/data/ragdoll_manual'), '--suite_timeout', $TimeoutSeconds, '--discard_raw_openmw_log',
    '--diagnostic_budget_mib', $DiagnosticMiB)
if ($Filter) { $argsList += @('--test_filter', $Filter) }
if ($List) { $argsList += '--list_tests' }

$failedAny = $false
foreach ($name in $names) {
    $start = Get-Date
    $ErrorActionPreference = 'Continue'
    $output = & python @argsList (Join-Path $suites $name) 2>&1 | ForEach-Object { "$_" }
    $ErrorActionPreference = 'Stop'
    $code = $LASTEXITCODE
    if ($List) { $output | Where-Object { $_ -notmatch '^\[' } ; continue }
    $lastError = ''
    $prevLine = ''
    foreach ($line in $output) {
        if ($line -match '^\[       OK \] (.*) \(([\d.]+) ms\)') {
            '{0,-5} {1,8:N1}s  {2} :: {3}' -f 'PASS', ([double]$Matches[2] / 1000), $name, $Matches[1]
        } elseif ($line -match '^\[  FAILED  \] (.*) \(([\d.]+) ms\)') {
            '{0,-5} {1,8:N1}s  {2} :: {3}' -f 'FAIL', ([double]$Matches[2] / 1000), $name, $Matches[1]
            "      first error: $(if ($prevLine.Length -gt 300) { $prevLine.Substring(0, 300) } else { $prevLine })"
            $failedAny = $true
        } elseif ($line -match '^\[  FAILED  \] fatal error: (.*)') {
            "FATAL {0}: {1}" -f $name, $Matches[1]
            $failedAny = $true
        } elseif ($line -match '^\[  WARNING \] (.*)') {
            "WARN  {0}: {1}" -f $name, $Matches[1]
        } elseif ($line -notmatch '^\[' -and $line.Trim()) {
            if (!$lastError) { $lastError = $line.Trim() }
        }
        if ($line -match '^\[ RUN      \]') { $lastError = '' }
        if ($line.Trim()) { $prevLine = $line.Trim() }
    }
    if ($code -ne 0 -and !$failedAny) { "FATAL {0}: runner exit {1}; last lines:" -f $name, $code; $output | Select-Object -Last 8; $failedAny = $true }
    '----- {0}: {1:N0}s real time, runner exit {2}' -f $name, ((Get-Date) - $start).TotalSeconds, $code
}
if (!$Keep) { Remove-Item -LiteralPath $WorkDir -Recurse -Force -ErrorAction SilentlyContinue }
else { "Logs kept in $WorkDir" }
if ($failedAny) { exit 1 }
