<#
The reaction bench (round four, 25 Nov): runs the scripted blow grid
(scripts/data/integration_tests/test_reaction_bench) with play defaults on and
turns it into a gallery run under build\overnight\round4\gallery.

usage: powershell -NoProfile -File tools\body\analysis\reaction_bench.ps1 -Run NAME
           [-Slice 01,03] [-Cells chest-front-s3,head-*-s2] [-Camera left,200,60] [-Frame 200x260] [-Merge] [-Note "what changed"] [-Engine path\openmw.exe]

-Slice picks cases by number (default 01,03,05,07: the core cells of each
victim state; 02,04,06,08 are the rest of the grid):
  01 standing core   02 standing rest   03 guarding core   04 guarding rest
  05 attacking core  06 attacking rest  07 reacting core   08 reacting rest
  09 guard blows (11 blocked hits through the game's applyGuardBlow)
  10 balance (Balance V3, 17 cells): feet crossed / 10 u apart, a re-hit 0.5 and
     1.0 s after the first plan's end, sideways pushes, held shield blocks, a
     knockdown at the threshold; measures stance width, crossings, steps per dv,
     the capture point's margin (reaction_bench_summary.py RUN_DIR --balance)
  Slice 10 first runs a probe (the single chest blow) to time its stagger plan's
  end for the re-hit cells (OPENMW_RAGDOLL_BENCH_PLAN_END); -NoProbe or setting
  that variable yourself skips it (default then 0.75 s).
core = front and back blows to the head, chest, abdomen and weapon arm, five strengths.
Tunables pass through the environment as for tools\test-kinetic.ps1, e.g.
  $env:OPENMW_RAGDOLL_X = '1'; tools\body\analysis\reaction_bench.ps1 -Run x-on -Note 'X on'
Then open build\overnight\round4\gallery\index.html and pick the run (and a
second one to show under it).
#>
param(
    [Parameter(Mandatory = $true)][string]$Run,
    [string[]]$Slice = @('01', '03', '05', '07'),
    [switch]$Merge,
    [string]$Note = '',
    [string]$Engine = '',
    # Keep the game's work folder (log, raw screenshots) and print its path.
    [switch]$KeepWork,
    # B0: only these cells, "region-dir-strength" or "state-region-dir-strength"
    # patterns, '*' or a strength prefix per part, e.g. -Cells chest-front-s3,head-*-s2
    [string[]]$Cells = @(),
    # The camera: "side,distance,height" (side right|left; default right,260,60).
    [string]$Camera = '',
    # Frame size in the strips, WxH (default 140x160).
    [string]$Frame = '',
    # The launcher's files, as KINETIC.cmd sets them (ragdoll.cfg, active-body.cfg,
    # kinetic-switches.cfg next to the engine). Off: the code's values (the baseline).
    [switch]$PlayFiles,
    # Slice 10: skip the probe run that times the first plan's end.
    [switch]$NoProbe
)
$ErrorActionPreference = 'Stop'
# powershell -File passes "01,03" as one string.
$Slice = @($Slice | ForEach-Object { $_ -split '[,\s]+' } | Where-Object { $_ } | ForEach-Object { '{0:D2}' -f [int]$_ })
$source = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $PSScriptRoot))
if ($Run -notmatch '^[\w.-]+$') { throw "Run name: letters, digits, . - _ only" }
$work = Join-Path $env:TEMP ('kinetic-bench-' + [guid]::NewGuid().ToString('N').Substring(0, 8))
# A fixed 60 Hz timeline: every frame is 1/60 s of game time whatever the
# screenshots cost, so a frame's time is exact and a cell repeats.
$env:OPENMW_RAGDOLL_TEST_RENDER_FPS = '60'
$env:OPENMW_RAGDOLL_BENCH_CELLS = (@($Cells | ForEach-Object { $_ -split '[,\s]+' } | Where-Object { $_ }) -join ',')
$engineDir = if ($Engine) { Split-Path -Parent $Engine } else { Join-Path $source 'build\overnight\testpkg' }
foreach ($pair in @(@('OPENMW_RAGDOLL_SETTINGS', 'ragdoll\ragdoll.cfg'), @('OPENMW_RAGDOLL_ACTIVE_BODY', 'ragdoll\active-body.cfg'), @('OPENMW_KINETIC_SWITCHES', 'kinetic-switches.cfg'))) {
    if ($PlayFiles -and (Test-Path (Join-Path $engineDir $pair[1]))) { Set-Item -Path ('Env:' + $pair[0]) -Value (Join-Path $engineDir $pair[1]) }
}
if ($Camera) { $env:OPENMW_RAGDOLL_BENCH_CAMERA = $Camera } else { Remove-Item Env:OPENMW_RAGDOLL_BENCH_CAMERA -ErrorAction SilentlyContinue }
if (!$env:OPENMW_RAGDOLL_BENCH_CELLS) { Remove-Item Env:OPENMW_RAGDOLL_BENCH_CELLS -ErrorAction SilentlyContinue }
$filter = ($Slice | ForEach-Object { "RBENCH%-$_ " }) -join ' || '
$cellCount = 40 * ($Slice | Where-Object { [int]$_ % 2 -eq 1 }).Count + 100 * ($Slice | Where-Object { [int]$_ % 2 -eq 0 }).Count
$timeout = [Math]::Max(900, 14 * $cellCount)
$testArgs = @{ Suite = 'test_reaction_bench'; Filter = $filter; Keep = $true; WorkDir = $work; TimeoutSeconds = $timeout }
if ($Engine) { $testArgs.Engine = $Engine }
$probeWork = $null
try {
    if ($Slice -contains '10' -and !$NoProbe -and !$env:OPENMW_RAGDOLL_BENCH_PLAN_END) {
        # RBENCH-10's re-hit cells strike again a set time after the first blow's
        # stagger plan ended; Lua cannot read the log, so time that end here on
        # the single chest blow (the same dummy, blow and state) and pass it on.
        $probeWork = $work + '-probe'
        $savedCells = $env:OPENMW_RAGDOLL_BENCH_CELLS
        $env:OPENMW_RAGDOLL_BENCH_CELLS = 'standing-chest-front-s3_solid'
        $probeArgs = @{ Suite = 'test_reaction_bench'; Filter = 'RBENCH%-10 '; Keep = $true; WorkDir = $probeWork; TimeoutSeconds = 600 }
        if ($Engine) { $probeArgs.Engine = $Engine }
        & (Join-Path $source 'tools\test-kinetic.ps1') @probeArgs
        if ($savedCells) { $env:OPENMW_RAGDOLL_BENCH_CELLS = $savedCells } else { Remove-Item Env:OPENMW_RAGDOLL_BENCH_CELLS -ErrorAction SilentlyContinue }
        $planEnd = & python (Join-Path $PSScriptRoot 'reaction_bench.py') $probeWork --plan-end
        if ($LASTEXITCODE -eq 0 -and $planEnd) {
            $env:OPENMW_RAGDOLL_BENCH_PLAN_END = "$planEnd".Trim()
            "Probe: the first plan ended $($env:OPENMW_RAGDOLL_BENCH_PLAN_END) s after the blow"
        } else { "Probe: no plan end found; the re-hit cells use 0.75 s" }
    }
    & (Join-Path $source 'tools\test-kinetic.ps1') @testArgs
    $py = @((Join-Path $PSScriptRoot 'reaction_bench.py'), $work, $Run, '--out',
        (Join-Path $source 'build\overnight\round4\gallery'))
    # (Windows PowerShell drops an empty argument, which left --note without its value.)
    if ($Note) { $py += @('--note', $Note) }
    if ($Merge) { $py += '--merge' }
    if ($Frame) { $py += @('--frame', $Frame) }
    & python @py
    if ($LASTEXITCODE -ne 0) { throw "reaction_bench.py failed ($LASTEXITCODE)" }
} finally {
    if ($KeepWork) { "Work folder kept: $work" }
    else { Remove-Item -LiteralPath $work -Recurse -Force -ErrorAction SilentlyContinue }
    if ($probeWork) { Remove-Item -LiteralPath $probeWork -Recurse -Force -ErrorAction SilentlyContinue }
}
