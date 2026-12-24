<#
The fight bench (Balance V3 overnight, 26 Nov): runs FIGHT-01
(scripts/data/integration_tests/test_arena_fight), a Hlaalu guard on the AI
against the player as a scripted opponent (approach, 6 blows, circle, back off,
stand; two rounds, about 70 s of game time), with play defaults on, and writes
the run under build\overnight\balance-v3\fight\<run>: summary.txt (the
measures), ft.tsv (the 20 Hz samples), strip.jpg (one frame a second from a
fixed camera) and the game log (fight.log.gz).

usage: $env:OPENMW_RAGDOLL_BALANCE_V3 = '2'
       powershell -NoProfile -File tools\body\analysis\fight_bench.ps1 -Run fight-s2-a
           [-Engine path\openmw.exe] [-Repeat 3] [-Rounds 2] [-NoShots] [-Note "what changed"] [-KeepWork] [-PlayFiles]
About 50 s a run. -Repeat 3 -Run fight-s4 makes fight-s4-a, -b, -c and prints them side by side.

Compare runs (the spread of each measure across them):
  python tools\body\analysis\fight_bench_summary.py fight-s2-a fight-s2-b fight-s2-c fight-s0
Tunables pass through the environment as for tools\test-kinetic.ps1.
#>
param(
    [Parameter(Mandatory = $true)][string]$Run,
    [string]$Engine = '',
    [int]$Rounds = 2,
    [switch]$NoShots,
    [string]$Note = '',
    [switch]$KeepWork,
    # The launcher's files next to the engine (as reaction_bench.ps1 -PlayFiles).
    [switch]$PlayFiles,
    [int]$Repeat = 1
)
$ErrorActionPreference = 'Stop'
$source = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $PSScriptRoot))
if ($Run -notmatch '^[\w.-]+$') { throw "Run name: letters, digits, . - _ only" }
# A fixed 60 Hz timeline (every frame 1/60 s of game time whatever the
# screenshots cost), so the script's phases fall on the same frames each run.
$env:OPENMW_RAGDOLL_TEST_RENDER_FPS = '60'
# RAGDOLL_DAMAGE lines: the blows landed, by whom on whom.
$env:OPENMW_RAGDOLL_DAMAGE_TRACE = '1'
$env:OPENMW_RAGDOLL_FIGHT_ROUNDS = "$Rounds"
$env:OPENMW_RAGDOLL_FIGHT_SHOTS = if ($NoShots) { '0' } else { '1' }
$engineDir = if ($Engine) { Split-Path -Parent $Engine } else { Join-Path $source 'build\overnight\testpkg' }
foreach ($pair in @(@('OPENMW_RAGDOLL_SETTINGS', 'ragdoll\ragdoll.cfg'), @('OPENMW_RAGDOLL_ACTIVE_BODY', 'ragdoll\active-body.cfg'), @('OPENMW_KINETIC_SWITCHES', 'kinetic-switches.cfg'))) {
    if ($PlayFiles -and (Test-Path (Join-Path $engineDir $pair[1]))) { Set-Item -Path ('Env:' + $pair[0]) -Value (Join-Path $engineDir $pair[1]) }
}
$stage = if ($env:OPENMW_RAGDOLL_BALANCE_V3) { $env:OPENMW_RAGDOLL_BALANCE_V3 } else { '0' }
# -Repeat N: N runs named <Run>-a, -b, ... and their side-by-side table (the
# fight differs run to run: Morrowind's dice are not seeded).
$names = if ($Repeat -gt 1) { @(0..($Repeat - 1) | ForEach-Object { $Run + '-' + [char](97 + $_) }) } else { @($Run) }
foreach ($name in $names) {
    $work = Join-Path $env:TEMP ('kinetic-fight-' + [guid]::NewGuid().ToString('N').Substring(0, 8))
    $testArgs = @{ Suite = 'test_arena_fight'; Filter = 'FIGHT%-01'; Keep = $true; WorkDir = $work; TimeoutSeconds = 900 }
    if ($Engine) { $testArgs.Engine = $Engine }
    $out = Join-Path $source ('build\overnight\balance-v3\fight\' + $name)
    try {
        & (Join-Path $source 'tools\test-kinetic.ps1') @testArgs
        $py = @((Join-Path $PSScriptRoot 'fight_bench_summary.py'), '--work', $work, '--out', $out, '--stage', $stage)
        # (Windows PowerShell drops an empty argument.)
        if ($Note) { $py += @('--note', $Note) }
        & python @py
        if ($LASTEXITCODE -ne 0) { throw "fight_bench_summary.py failed ($LASTEXITCODE)" }
    } finally {
        if ($KeepWork) { "Work folder kept: $work" }
        else { Remove-Item -LiteralPath $work -Recurse -Force -ErrorAction SilentlyContinue }
    }
}
if ($names.Count -gt 1) { & python (Join-Path $PSScriptRoot 'fight_bench_summary.py') @names }
