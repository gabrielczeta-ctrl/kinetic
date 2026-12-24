# Arena movement bench (27 Nov, docs\ragdoll\MOVEMENT-TARGET.html): the arena's flat floor, two
# default opponents (endless), the player standing; the motion recorder on. Scores the run
# with motion_metrics.py against the motion-capture references, so builds and switches can
# be compared on the same fight.
#
#   tools\body\analysis\arena_bench.ps1 -Run name -Engine path\openmw.exe [-Stage 7]
#       [-Env @{ OPENMW_RAGDOLL_BAL3_TUNE = '...' }] [-Seconds 95] [-Package dist\...]
#
# The engine runs from a copy of the package (build\overnight\arena-bench\pkg) so the played
# folder's logs and saves are not touched. Output: build\overnight\arena-bench\runs\<name>.
param(
    [Parameter(Mandatory)][string]$Run,
    [Parameter(Mandatory)][string]$Engine,
    [string]$Stage = '7',
    [hashtable]$Env = @{},
    [int]$Timeout = 200,
    [string]$Package = ''
)
$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '..\..\..')).Path
$root = Join-Path $repo 'build\overnight\arena-bench'
$pkg = Join-Path $root 'pkg'
if (-not $Package) { $Package = Get-ChildItem (Join-Path $repo 'dist') -Directory -Filter 'KINETIC-tech-demo-*' | Sort-Object LastWriteTime | Select-Object -Last 1 -ExpandProperty FullName }
if (-not (Test-Path (Join-Path $pkg 'KINETIC-Arena.cmd'))) {
    New-Item -ItemType Directory -Force $pkg | Out-Null
    robocopy $Package $pkg /E /XD (Join-Path $Package 'config\logs') (Join-Path $Package 'userdata\saves') /NFL /NDL /NJH /NJS /NP | Out-Null
}
Copy-Item $Engine (Join-Path $pkg 'openmw.exe') -Force
$out = Join-Path $root "runs\$Run"
New-Item -ItemType Directory -Force $out | Out-Null
Get-ChildItem $out -Filter 'motion_*.csv' -ErrorAction SilentlyContinue | Remove-Item -Force
$benchData = Join-Path $repo 'tools\body\analysis\arena_bench'
$saved = @{}
$set = @{ OPENMW_RAGDOLL_BALANCE_V3 = $Stage; OPENMW_RAGDOLL_MOTION_RECORD = $out } + $Env
foreach ($k in $set.Keys) { $saved[$k] = [Environment]::GetEnvironmentVariable($k); [Environment]::SetEnvironmentVariable($k, [string]$set[$k]) }
try {
    # cmd /c strips the outer quotes of a line that starts with one: the whole line is quoted again.
    $line = "/c `"`"$(Join-Path $pkg 'KINETIC-Arena.cmd')`" `"--data=$benchData`" --content=kinetic_arena_bench.omwscripts --no-sound=1`""
    $p = Start-Process -FilePath 'cmd.exe' -ArgumentList $line -PassThru -WindowStyle Minimized
    if (-not $p.WaitForExit($Timeout * 1000)) {
        Get-Process openmw -ErrorAction SilentlyContinue | Where-Object { $_.Path -like "$pkg*" } | Stop-Process -Force
        $p | Stop-Process -Force -ErrorAction SilentlyContinue
        Write-Warning "timed out after $Timeout s"
    }
} finally {
    foreach ($k in $saved.Keys) { [Environment]::SetEnvironmentVariable($k, $saved[$k]) }
}
Copy-Item (Join-Path $pkg 'config\openmw.log') (Join-Path $out 'openmw.log') -Force
$csv = Get-ChildItem $out -Filter 'motion_*.csv' | Select-Object -First 1
if (-not $csv) { throw "no motion recording in $out" }
"stage=$Stage env=$(($Env.GetEnumerator() | ForEach-Object { "$($_.Key)=$($_.Value)" }) -join ' ')" | Set-Content (Join-Path $out 'run.txt') -Encoding utf8
python (Join-Path $repo 'tools\body\analysis\motion_metrics.py') $csv.FullName --player --refs (Join-Path $repo 'build\reference-motion\ref_all.json') --json (Join-Path $out 'metrics.json') | Tee-Object (Join-Path $out 'scorecard.txt')
$errors = (Select-String -Path (Join-Path $out 'openmw.log') -Pattern '^\[[0-9:.]+ E\]' | Measure-Object).Count
"log error lines: $errors; falls: $((Select-String -Path (Join-Path $out 'openmw.log') -Pattern 'RAGDOLL_FALL_DECIDED' | Measure-Object).Count)"
