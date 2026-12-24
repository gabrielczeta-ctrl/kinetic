<#
Unattended guard fights for the guard-movement fix's test phase
(docs/ragdoll/GUARD-MOVEMENT-PLAN.md): runs tools/smoke-kinetic.ps1 with
tools/package/guard-fight-start.txt (two Imperial guards set on Balmora's
Hlaalu guards, the player standing by) and keeps each run's log under
build\guard-tests\<label>.log. The reactions launcher's switches are set as
KINETIC-Fight-Reactions.cmd sets them; -NewSwitches adds the four
guard-movement switches (off: the same run without them).

usage: powershell -File tools/guard-fight-runs.ps1 -Package dist\X -Label NAME [-NewSwitches] [-Seconds 120]
Then: python tools/guard-metrics.py build\guard-tests\*.log
#>
param(
    [Parameter(Mandatory = $true)][string]$Package,
    [Parameter(Mandatory = $true)][string]$Label,
    [switch]$NewSwitches,
    [int]$Seconds = 120,
    [string]$ScriptRun = '',
    [string]$Start = 'Seyda Neen',
    # With -NewSwitches: leave these out (e.g. COMBAT_GROUNDING), for an A/B.
    [string[]]$Omit = @()
)
$ErrorActionPreference = 'Stop'
$source = Split-Path -Parent $PSScriptRoot
if (!$ScriptRun) { $ScriptRun = Join-Path $source 'tools\package\guard-fight-start.txt' }
$out = Join-Path $source 'build\guard-tests'
New-Item -ItemType Directory -Force -Path $out | Out-Null

# As tools/package/KINETIC-Fight-Reactions.cmd (before the guard-movement switches).
$env:OPENMW_RAGDOLL_RXN2_STEP_NEED = '20,60'
$env:OPENMW_RAGDOLL_RXN2_PELVIS_HOLD = '1.2'
$env:OPENMW_RAGDOLL_RXN2_ARMS_TIER = '1'
$env:OPENMW_RAGDOLL_RXN2_POISE_DEBT = '1,0.5'
$env:OPENMW_RAGDOLL_REACTION_V2_TUNE = ',0.275'
$env:OPENMW_RAGDOLL_RXN2_GUARD_FLING = '0.8'
$env:OPENMW_RAGDOLL_RXN2_GUARD_PUSH = '0.5,0.5'
$env:OPENMW_RAGDOLL_RXN2_GUARD_TIER = '2,1'
$env:OPENMW_RAGDOLL_RXN2_NO_STUMBLE_WALK = '1'
$env:OPENMW_RAGDOLL_SOFT_ROOT_ARM_FORCE_TO_CHEST = '1'
# Logging only: a PLAY_METRICS line per 20 s of moving (an older engine reads it as "on", 60 s).
$env:OPENMW_RAGDOLL_PLAY_METRICS = '20'
$names = 'OPENMW_RAGDOLL_DUEL_PATH_NEAR', 'OPENMW_RAGDOLL_RXN2_HOLD_CAPSULE', 'OPENMW_RAGDOLL_LEGS_LEAD_COMBAT',
    'OPENMW_RAGDOLL_COMBAT_GROUNDING'
foreach ($n in $names) { Remove-Item -Path "Env:$n" -ErrorAction SilentlyContinue }
if ($NewSwitches) {
    $env:OPENMW_RAGDOLL_DUEL_PATH_NEAR = '200,1.5,1.0,64,0.5'
    $env:OPENMW_RAGDOLL_RXN2_HOLD_CAPSULE = '1,0,0,1'
    $env:OPENMW_RAGDOLL_LEGS_LEAD_COMBAT = '1,0.6,280,60,30,1,1.5'
    $env:OPENMW_RAGDOLL_COMBAT_GROUNDING = '1,0.3,-200,24'
    foreach ($o in $Omit) { Remove-Item -Path "Env:OPENMW_RAGDOLL_$o" -ErrorAction SilentlyContinue }
}

& powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $PSScriptRoot 'smoke-kinetic.ps1') -Package $Package `
    -Seconds $Seconds -Start $Start -ScriptRun $ScriptRun
$smokeExit = $LASTEXITCODE
Copy-Item -LiteralPath (Join-Path $source 'build\smoke\config\openmw.log') -Destination (Join-Path $out "$Label.log") -Force
Write-Output "Kept build\guard-tests\$Label.log (smoke exit $smokeExit)"
