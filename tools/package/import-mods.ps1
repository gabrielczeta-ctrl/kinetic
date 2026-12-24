<#
  KINETIC: copies the mod list of your normal OpenMW setup into mods.cfg.
  Called by KINETIC.cmd on the first run and by KINETIC-Mods.cmd (run it again
  any time; drop an openmw.cfg on it to import that one instead).

  Reads openmw.cfg's data=, content=, fallback-archive= and groundcover= lines,
  leaves out the base game (KINETIC loads it), and asks once whether to switch
  the mods on. A content file or archive that is in none of the data folders
  is written switched off with a note: OpenMW stops at a missing content file.
#>
param(
    [Parameter(Mandatory)] [string]$Kinetic,
    [string]$MorrowindData = '',
    [string]$OpenMWCfg = '',
    [switch]$Yes
)
$ErrorActionPreference = 'Stop'
$modsCfg = Join-Path $Kinetic 'mods.cfg'
$header = @(
    '# KINETIC mods: the data=, content=, fallback-archive= and groundcover= lines of openmw.cfg.',
    '# A line starting with # is off: remove the # to load it. Morrowind, Tribunal and',
    '# Bloodmoon are loaded already. Run KINETIC-Mods.cmd to import your OpenMW list again.')

# OpenMW's own folder: Documents may be moved (OneDrive) or renamed (Documentos).
$userData = Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'My Games\OpenMW'
if (!$OpenMWCfg) { $OpenMWCfg = Join-Path $userData 'openmw.cfg' }
if (!(Test-Path -LiteralPath $OpenMWCfg)) {
    Write-Host "No OpenMW setup found at $OpenMWCfg"
    $typed = Read-Host 'Path of your openmw.cfg (Enter: no mods)'
    $OpenMWCfg = $typed.Trim('"', ' ')
}
if (!$OpenMWCfg -or !(Test-Path -LiteralPath $OpenMWCfg -PathType Leaf)) {
    if (!(Test-Path -LiteralPath $modsCfg)) { [IO.File]::WriteAllLines($modsCfg, $header) }
    Write-Host 'No mods imported.'
    exit 0
}
$cfgDir = Split-Path -Parent (Resolve-Path -LiteralPath $OpenMWCfg).Path

# A value as OpenMW reads it: "quoted" with & escaping & and ", tokens, relative
# to the cfg's folder.
function Read-Value([string]$value) {
    $value = $value.Trim()
    if ($value.StartsWith('"')) {
        $out = New-Object Text.StringBuilder
        for ($i = 1; $i -lt $value.Length; $i++) {
            $c = $value[$i]
            if ($c -eq '&' -and $i + 1 -lt $value.Length) { $i++; [void]$out.Append($value[$i]) }
            elseif ($c -eq '"') { break }
            else { [void]$out.Append($c) }
        }
        $value = $out.ToString()
    }
    return $value
}
function Resolve-DataPath([string]$path) {
    if ($path -match '\?(resources|local|global)\?') { return $null }
    $path = $path -replace '\?(userdata|userconfig)\?', ($userData + '\')
    if (![IO.Path]::IsPathRooted($path)) { $path = Join-Path $cfgDir $path }
    try { return [IO.Path]::GetFullPath($path).TrimEnd('\') } catch { return $null }
}

$base = @('morrowind.esm', 'tribunal.esm', 'bloodmoon.esm', 'builtin.omwscripts',
          'morrowind.bsa', 'tribunal.bsa', 'bloodmoon.bsa')
$mwFull = if ($MorrowindData) { Resolve-DataPath $MorrowindData } else { $null }
$dataDirs = New-Object Collections.Generic.List[string]
if ($mwFull) { $dataDirs.Add($mwFull) }
$entries = New-Object Collections.Generic.List[object]
$dataLocal = Join-Path $userData 'data'

foreach ($line in [IO.File]::ReadAllLines($OpenMWCfg)) {
    if ($line -notmatch '^\s*(data|data-local|content|fallback-archive|groundcover)\s*=(.*)$') { continue }
    $key = $Matches[1]; $value = Read-Value $Matches[2]
    if (!$value) { continue }
    if ($key -eq 'data-local') { $resolved = Resolve-DataPath $value; if ($resolved) { $dataLocal = $resolved }; continue }
    if ($key -eq 'data') {
        $full = Resolve-DataPath $value
        if (!$full -or ($mwFull -and $full -ieq $mwFull) -or $dataDirs -icontains $full) { continue }
        $dataDirs.Add($full)
        $entries.Add([pscustomobject]@{ Key = 'data'; Value = $full; Missing = !(Test-Path -LiteralPath $full) })
        continue
    }
    if ($base -icontains $value) { continue }
    $entries.Add([pscustomobject]@{ Key = $key; Value = $value; Missing = $false })
}
# OpenMW's data-local folder (mods dropped straight into it) loads last.
if ((Test-Path -LiteralPath $dataLocal) -and (Get-ChildItem -LiteralPath $dataLocal -Force | Select-Object -First 1) -and
    !($dataDirs -icontains $dataLocal)) {
    $dataDirs.Add($dataLocal)
    $entries.Add([pscustomobject]@{ Key = 'data'; Value = $dataLocal; Missing = $false })
}
foreach ($entry in $entries) {
    if ($entry.Key -eq 'data') { continue }
    $found = $false
    foreach ($dir in $dataDirs) { if (Test-Path -LiteralPath (Join-Path $dir $entry.Value)) { $found = $true; break } }
    $entry.Missing = !$found
}

$files = @($entries | Where-Object { $_.Key -ne 'data' })
$usable = @($files | Where-Object { !$_.Missing })
$missing = @($files | Where-Object { $_.Missing })
Write-Host ''
Write-Host "OpenMW setup: $OpenMWCfg"
if (!$files.Count) {
    Write-Host 'It loads no mods beyond the base game.'
    [IO.File]::WriteAllLines($modsCfg, $header)
    exit 0
}
Write-Host "$($usable.Count) mod file(s) found:"
$usable | ForEach-Object { Write-Host "  $($_.Value)" }
if ($missing.Count) {
    Write-Host "$($missing.Count) listed but not found in any data folder (left off):"
    $missing | ForEach-Object { Write-Host "  $($_.Value)" }
}
Write-Host ''
Write-Host 'KINETIC was tested on the base game. Mods that change melee combat (attack, block,'
Write-Host 'combat AI) or physics will fight it; mods.cfg can switch any of them off later.'
$on = $Yes
if (!$on -and $usable.Count) {
    $answer = Read-Host 'Load these mods with KINETIC? [Y/n]'
    $on = $answer -notmatch '^\s*n'
}

$lines = New-Object Collections.Generic.List[string]
$header | ForEach-Object { $lines.Add($_) }
$lines.Add("# Imported from $OpenMWCfg on $(Get-Date -Format 'yyyy-MM-dd HH:mm').")
foreach ($entry in $entries) {
    $text = if ($entry.Key -eq 'data') { "data=$($entry.Value)" } else { "$($entry.Key)=$($entry.Value)" }
    if ($entry.Missing) { $lines.Add("#$text    # not found") }
    elseif ($on) { $lines.Add($text) }
    else { $lines.Add("#$text") }
}
# In the console's code page: KINETIC.cmd reads it with for /f, which decodes that.
$oem = [Text.Encoding]::GetEncoding([Globalization.CultureInfo]::CurrentCulture.TextInfo.OEMCodePage)
[IO.File]::WriteAllLines($modsCfg, $lines, $oem)
if ($on) { Write-Host "Mods on. The list is in $modsCfg" }
else { Write-Host "Mods written switched off to $modsCfg" }
