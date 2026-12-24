<#
Builds the KINETIC setup program (Inno Setup 6) from a release package.

usage: powershell -File tools/build-installer.ps1 -Version 1.0.0-beta.1 -Package <folder> [-OutDir dist\installer]
         [-CheckOnly] [-LocalTest] [-WorkDir dir]

-Package is a folder made by tools/package-kinetic.ps1 -Release -SourceUrl <address>
that nobody has played in. The script stops if the package has a player's files,
development files, Morrowind's files, or this PC's user name and folders in it.

Writes to -OutDir:
  KINETIC-<version>-setup.exe          the setup program (not signed)
  KINETIC-<version>-setup.exe.sha256   its SHA-256
  releases.json                        one line for each version built
Nothing is uploaded.

-CheckOnly   does everything up to the compiler, which it does not need.
-LocalTest   for trying the setup program on your own PC: an unpublished source
             and this PC's folder names only give a warning. The file is named
             KINETIC-<version>-LOCAL-TEST-setup.exe, is not listed in
             releases.json and must not be passed on.
#>
param(
    [Parameter(Mandatory = $true)][string]$Version,
    [Parameter(Mandatory = $true)][string]$Package,
    [string]$OutDir = '',
    # Scratch folder for the files the compiler reads. Deleted and made again.
    [string]$WorkDir = '',
    [switch]$CheckOnly,
    [switch]$LocalTest
)
$ErrorActionPreference = 'Stop'
$source = Split-Path -Parent $PSScriptRoot
$project = Join-Path $PSScriptRoot 'installer'
if (!$OutDir) { $OutDir = Join-Path $source 'dist\installer' }
if (!$WorkDir) { $WorkDir = Join-Path $source 'build\installer' }
$OutDir = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutDir)
$WorkDir = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($WorkDir)
$utf8 = [Text.UTF8Encoding]::new($false)
$utf8Bom = [Text.UTF8Encoding]::new($true)

# ---------------------------------------------------------------------------
# The version and its channel: 1.0.0 is stable, 1.0.0-beta.1 and -rc.1 are beta,
# any other label is dev. Each channel updates only itself (one AppId).
if ($Version -notmatch '^(\d{1,4})\.(\d{1,4})\.(\d{1,4})(?:-([a-z]+)\.(\d{1,4}))?$') {
    throw "Version must look like 1.0.0 or 1.0.0-beta.1: $Version"
}
$label = $Matches[4]
$numbers = '{0}.{1}.{2}.{3}' -f $Matches[1], $Matches[2], $Matches[3], $(if ($label) { $Matches[5] } else { 0 })
$channel = if (!$label) { 'stable' } elseif ($label -in @('beta', 'rc')) { 'beta' } else { 'dev' }
$title = if ($channel -eq 'stable') { 'KINETIC' } else { "KINETIC $channel" }

# ---------------------------------------------------------------------------
# The compiler, before any slow work.
function Find-Compiler {
    $command = Get-Command ISCC.exe -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($command) { return $command.Source }
    foreach ($root in @(${env:ProgramFiles(x86)}, $env:ProgramFiles, (Join-Path $env:LOCALAPPDATA 'Programs'))) {
        if (!$root) { continue }
        $path = Join-Path $root 'Inno Setup 6\ISCC.exe'
        if (Test-Path -LiteralPath $path) { return $path }
    }
    return $null
}
$compiler = Find-Compiler
if (!$compiler -and !$CheckOnly) {
    [Console]::Error.WriteLine('Inno Setup 6 (ISCC.exe, 6.4 or newer) is not installed: get it from https://jrsoftware.org/isdl.php and run this again.')
    exit 1
}

# ---------------------------------------------------------------------------
# The package.
if (!(Test-Path -LiteralPath $Package -PathType Container)) { throw "Package folder not found: $Package" }
$Package = (Resolve-Path -LiteralPath $Package).ProviderPath.TrimEnd('\')
$problems = New-Object Collections.Generic.List[string]

foreach ($name in @('openmw.exe', 'openmw-launcher.exe', 'openmw.cfg', 'KINETIC.cmd', 'KINETIC-Arena.cmd',
        'README.txt', 'LICENSE.txt', 'THIRD-PARTY-NOTICES.txt', 'SOURCE.txt', 'VERSION.txt',
        'data\kinetic.omwscripts', 'ragdoll\ragdoll.cfg', 'resources\version')) {
    if (!(Test-Path -LiteralPath (Join-Path $Package $name) -PathType Leaf)) { $problems.Add("missing: $name") }
}
# A player's own files (the launcher and the game write them).
foreach ($name in @('config', 'userdata', 'morrowind-data.txt', 'kinetic-switches.cfg', 'kinetic-tuning.cfg',
        'kinetic_combat.cfg', 'mods.cfg', 'mods.cfg.bak')) {
    if (Test-Path -LiteralPath (Join-Path $Package $name)) { $problems.Add("a player's own: $name (package into a new folder)") }
}
# What package-kinetic.ps1 adds without -Release or with -Record.
foreach ($name in @('KINETIC-Arena-Proper.cmd', 'KINETIC-Fight.cmd', 'KINETIC-Mods.cmd', 'import-mods.ps1',
        'fight-start.txt', 'KINETIC-Arena-Balance.cmd', 'KINETIC-Fight-Reactions.cmd', 'KINETIC-Fight-Catch.cmd',
        'KINETIC-Fists-Test.cmd', 'fists-start.txt', 'recordings.txt')) {
    if (Test-Path -LiteralPath (Join-Path $Package $name)) { $problems.Add("development file: $name (package with -Release)") }
}

function Stop-OnProblems {
    if (!$problems.Count) { return }
    $lines = @($problems | Select-Object -Unique)
    [Console]::Error.WriteLine("This package cannot be released ($($lines.Count) problem(s)):")
    $lines | Select-Object -First 40 | ForEach-Object { [Console]::Error.WriteLine("  $_") }
    exit 1
}
# A played or development folder can hold gigabytes: do not read all of it.
Stop-OnProblems

# Bethesda's files, by type and by name; saves and logs.
$bethesdaTypes = @('.esm', '.bsa', '.bik', '.fnt')
$privateTypes = @('.ess', '.omwsave', '.log', '.dmp', '.pdb')
$bethesdaNames = @('morrowind.exe', 'morrowind.ini', 'morrowind launcher.exe', 'tes construction set.exe', 'data files',
    'adamantiumarmor.esp', 'areaeffectarrows.esp', 'bcsounds.esp', 'ebq_artifact.esp', 'entertainers.esp',
    'lefemmarmor.esp', 'master_index.esp', 'siege at firemoth.esp')

# This PC's folders and the developer's e-mail, as a program may hold them (8 or 16 bit).
$latin = [Text.Encoding]::GetEncoding(28591)
$needles = New-Object Collections.Generic.List[string]
foreach ($folder in @($env:USERPROFILE, $source) | Select-Object -Unique) {
    $needles.Add($folder); $needles.Add($folder.Replace('\', '/')); $needles.Add($folder.Replace('\', '\\'))
}
$mail = (& git -C $source config user.email | Out-String).Trim()
if ($mail) { $needles.Add($mail) }
$needles = @($needles) + @($needles | ForEach-Object { $latin.GetString([Text.Encoding]::Unicode.GetBytes($_)) })

function Test-Content($files, [string]$root) {
    foreach ($file in $files) {
        $relative = $file.FullName.Substring($root.Length + 1)
        $extension = $file.Extension.ToLowerInvariant()
        if ($relative -match '[^\x20-\x7E]') { $problems.Add("file name with special letters: $relative") }
        $parts = @($relative.ToLowerInvariant() -split '\\')
        if ($bethesdaTypes -contains $extension -or @($parts | Where-Object { $bethesdaNames -contains $_ }).Count) {
            $problems.Add("Morrowind's own file: $relative")
            continue
        }
        if ($privateTypes -contains $extension) { $problems.Add("save, log or debug file: $relative"); continue }
        $text = $latin.GetString([IO.File]::ReadAllBytes($file.FullName))
        if ($text.StartsWith('BIK', [StringComparison]::Ordinal)) { $problems.Add("a Bink film: $relative") }
        foreach ($needle in $needles) {
            if ($text.IndexOf($needle, [StringComparison]::OrdinalIgnoreCase) -lt 0) { continue }
            $message = "this PC's folder names or e-mail: $relative"
            if ($LocalTest) { Write-Warning $message } else { $problems.Add($message) }
            break
        }
    }
}
$files = @(Get-ChildItem -LiteralPath $Package -Recurse -File -Force | Sort-Object FullName)
Test-Content $files $Package

# The licence and the address of the source (GPL-3.0).
$licence = Join-Path $Package 'LICENSE.txt'
if (Test-Path -LiteralPath $licence) {
    $packaged = [IO.File]::ReadAllText($licence) -replace "`r`n", "`n"
    $ours = [IO.File]::ReadAllText((Join-Path $source 'LICENSE')) -replace "`r`n", "`n"
    if ($packaged -cne $ours) { $problems.Add("LICENSE.txt is not this repository's LICENSE") }
}
$sourceUrl = ''
$sourceLines = @()
if (Test-Path -LiteralPath (Join-Path $Package 'SOURCE.txt')) {
    $sourceLines = @([IO.File]::ReadAllLines((Join-Path $Package 'SOURCE.txt')))
    foreach ($line in $sourceLines) { if ($line -match '^Repository: (https://[^\s"{}]+)$') { $sourceUrl = $Matches[1] } }
    if (!$sourceUrl) {
        $message = 'SOURCE.txt has no address for the source: publish it and package with -SourceUrl'
        if ($LocalTest) { Write-Warning $message } else { $problems.Add($message) }
    }
}

# ---------------------------------------------------------------------------
# The mod patches (tools/installer/mod-patches.json).
$patchList = Join-Path $project 'mod-patches.json'
$patches = @((Get-Content -Raw -Encoding UTF8 -LiteralPath $patchList | ConvertFrom-Json).patches)
$patchFiles = @()
$seen = @{}
foreach ($patch in $patches) {
    if ($patch.id -cnotmatch '^[a-z][a-z0-9_]*$' -or $seen[$patch.id]) {
        $problems.Add("mod-patches.json: an id is missing, used twice or has other characters than a-z, 0-9 and _: $($patch.id)")
        continue
    }
    $seen[$patch.id] = $true
    foreach ($text in @($patch.name, $patch.text.en, $patch.text.es)) {
        if (!$text -or $text -match '[\r\n{}]') { $problems.Add("mod-patches.json: $($patch.id) needs name, text.en and text.es, each one line without braces") }
    }
    $folder = Join-Path $project "patches\$($patch.id)"
    if (!(Test-Path -LiteralPath $folder -PathType Container)) { $problems.Add("mod patch folder missing: tools/installer/patches/$($patch.id)"); continue }
    foreach ($content in @($patch.content)) {
        if (!$content -or $content -match '[|"{}]' -or !(Test-Path -LiteralPath (Join-Path $folder $content) -PathType Leaf)) {
            $problems.Add("mod-patches.json: $($patch.id) loads a file its folder does not have: $content")
        }
    }
    $found = @(Get-ChildItem -LiteralPath $folder -Recurse -File -Force | Sort-Object FullName)
    Test-Content $found $folder
    foreach ($file in $found) {
        $patchFiles += [pscustomobject]@{ Path = $file.FullName; Name = "mod-patches\$($patch.id)\" + $file.FullName.Substring($folder.Length + 1) }
    }
}

Stop-OnProblems
# The engine needs Microsoft's C++ runtime; a PC without it cannot start the game.
if (!(Test-Path -LiteralPath (Join-Path $Package 'vcruntime140.dll'))) {
    Write-Warning 'The package has no vcruntime140.dll / msvcp140.dll: the game will not start on a PC without the Visual C++ runtime.'
}
$size = ($files | Measure-Object Length -Sum).Sum / 1MB
Write-Output ("Package checked: {0} files, {1:N0} MB. Version {2}, channel {3}." -f $files.Count, $size, $Version, $channel)
Write-Output ("VERSION.txt of the package: " + ([IO.File]::ReadAllText((Join-Path $Package 'VERSION.txt')).Trim()))

# ---------------------------------------------------------------------------
# The compiler's files: the project with CRLF and a byte order mark, and what is
# made from the package.
$marker = Join-Path $WorkDir 'made-by-build-installer.txt'
if (Test-Path -LiteralPath $WorkDir) {
    # Only a folder this script made is ever deleted.
    if (!(Test-Path -LiteralPath $marker) -and (Get-ChildItem -LiteralPath $WorkDir -Force | Select-Object -First 1)) {
        throw "WorkDir is not empty and was not made by this script: $WorkDir"
    }
    Remove-Item -LiteralPath $WorkDir -Recurse -Force
}
New-Item -ItemType Directory -Force -Path $WorkDir | Out-Null
[IO.File]::WriteAllText($marker, "Made by tools/build-installer.ps1, which deletes this folder.`r`n", $utf8)

function Write-Text([string]$name, [string]$text, $encoding) {
    [IO.File]::WriteAllText((Join-Path $WorkDir $name), (($text -replace "`r`n", "`n") -replace "`n", "`r`n"), $encoding)
}
foreach ($name in @('kinetic.iss', 'text-en.iss', 'text-es.iss')) {
    Write-Text $name ([IO.File]::ReadAllText((Join-Path $project $name), $utf8)) $utf8Bom
}

$sourceText = if ($sourceUrl) { $sourceLines | Where-Object { $_ -match '^(Repository|Commit|Tag): ' } }
else { 'This is a local test build. Its source is not published: do not pass it on.' }
$gpl = [IO.File]::ReadAllText($licence)
foreach ($language in @('en', 'es')) {
    $intro = [IO.File]::ReadAllText((Join-Path $project "licence-$language.txt"), $utf8)
    Write-Text "licence-$language.txt" ($intro.Replace('@SOURCE@', (@($sourceText) -join "`n")) + $gpl) $utf8Bom
}

$outName = "KINETIC-$Version" + $(if ($LocalTest) { '-LOCAL-TEST' }) + '-setup'
$defines = [ordered]@{ Version = $Version; VersionNumbers = $numbers; Channel = $channel; Title = $title
    DefaultFolder = 'KINETIC'; Package = $Package; OutDir = $OutDir; OutName = $outName; SourceUrl = $sourceUrl }
$text = "; Written by build-installer.ps1.`n"
foreach ($name in $defines.Keys) {
    if ($defines[$name].Contains('"')) { throw "A quotation mark in ${name}: $($defines[$name])" }
    $text += "#define $name `"$($defines[$name])`"`n"
}
Write-Text 'defines.iss' $text $utf8Bom

# One entry, one text for each language and one AddPatch call for each patch. A
# Pascal text doubles its ', a message its %.
$text = "; Written by build-installer.ps1 from mod-patches.json.`n"
if ($patches.Count) {
    $text += "[Files]`n"
    foreach ($patch in $patches) {
        $text += "Source: `"$(Join-Path $project "patches\$($patch.id)")\*`"; DestDir: `"{app}\mod-patches\$($patch.id)`"; " +
            "Flags: ignoreversion recursesubdirs; Check: PatchChosen('$($patch.id)')`n"
    }
    $text += "[CustomMessages]`n"
    foreach ($patch in $patches) {
        $text += "english.Patch_$($patch.id)=$($patch.text.en.Replace('%', '%%'))`n"
        $text += "spanish.Patch_$($patch.id)=$($patch.text.es.Replace('%', '%%'))`n"
    }
}
$text += "[Code]`nprocedure AddPatches;`nbegin`n"
foreach ($patch in $patches) {
    $text += "  AddPatch('$($patch.id)', '$($patch.name.Replace("'", "''"))', '$((@($patch.content) -join '|').Replace("'", "''"))');`n"
}
$text += "end;`n"
Write-Text 'patches.iss' $text $utf8Bom

# What this version installs, for the next version's clean-up. fight-start.txt
# is the player's once it is there.
$text = New-Object Text.StringBuilder
$all = @($files | ForEach-Object { [pscustomobject]@{ Path = $_.FullName; Name = $_.FullName.Substring($Package.Length + 1) } }) + $patchFiles
foreach ($file in $all) {
    if ($file.Name -eq 'fight-start.txt') { continue }
    $hash = (Get-FileHash -Algorithm SHA256 -LiteralPath $file.Path).Hash.ToLowerInvariant()
    [void]$text.Append("$hash $($file.Name)`n")
}
Write-Text 'files.txt' $text.ToString() $utf8

$python = Get-Command python -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
if (!$python) { throw 'Python with Pillow is needed for the pictures (python -m pip install pillow).' }
& $python.Source (Join-Path $project 'make-art.py') (Join-Path $source 'scripts\data\ragdoll_manual\textures') (Join-Path $WorkDir 'art')
if ($LASTEXITCODE) { throw 'make-art.py failed (it needs Pillow: python -m pip install pillow).' }

if ($CheckOnly) {
    Write-Output "Everything before the compiler is done: $WorkDir"
    if (!$compiler) { Write-Output 'Inno Setup 6 is not installed, so nothing was compiled.' }
    exit 0
}

# ---------------------------------------------------------------------------
# Compile, hash, list.
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
$setup = Join-Path $OutDir "$outName.exe"
if (Test-Path -LiteralPath $setup) { Write-Warning "Replacing $setup"; Remove-Item -LiteralPath $setup -Force }
& $compiler /Qp (Join-Path $WorkDir 'kinetic.iss')
if ($LASTEXITCODE) { throw "Inno Setup stopped with error $LASTEXITCODE." }
if (!(Test-Path -LiteralPath $setup)) { throw "The compiler did not write $setup" }
$hash = (Get-FileHash -Algorithm SHA256 -LiteralPath $setup).Hash.ToLowerInvariant()
[IO.File]::WriteAllText("$setup.sha256", "$hash *$outName.exe`n", $utf8)

if (!$LocalTest) {
    # One line for each version, the newest last. Building a version again replaces its line.
    $listPath = Join-Path $OutDir 'releases.json'
    $entries = @()
    if (Test-Path -LiteralPath $listPath) {
        # Two steps: PowerShell 5.1 hands a JSON list on as one object.
        $old = [IO.File]::ReadAllText($listPath) | ConvertFrom-Json
        $entries = @($old | Where-Object { $_.version -ne $Version })
    }
    $entries += [pscustomobject][ordered]@{ version = $Version; channel = $channel
        date = [DateTime]::UtcNow.ToString('yyyy-MM-dd'); file = "$outName.exe"
        size = (Get-Item -LiteralPath $setup).Length; sha256 = $hash }
    $json = "[`n" + ((@($entries) | ForEach-Object { '  ' + ($_ | ConvertTo-Json -Compress) }) -join ",`n") + "`n]`n"
    [IO.File]::WriteAllText($listPath, $json, $utf8)
}
Remove-Item -LiteralPath $WorkDir -Recurse -Force
Write-Output ("Setup program: {0} ({1:N0} MB)" -f $setup, ((Get-Item -LiteralPath $setup).Length / 1MB))
Write-Output "SHA-256: $hash"
if ($LocalTest) { Write-Warning 'A local test build: do not pass it on.' }
