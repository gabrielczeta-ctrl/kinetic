<#
Builds the KINETIC portable package: one folder that runs on its own over
Morrowind's Data Files.

  openmw.exe + DLLs + osgPlugins + resources   from this project's build\ and deps  ragdoll\                                     profile, settings, gaits
  data\                                        kinetic.omwscripts (Options > Scripts > KINETIC)
  KINETIC.cmd, README.txt

Everything lives in this project folder:
  build\Release\openmw.exe     the engine (tools/build-kinetic.ps1)
  deps\vcpkg-x64-windows\      the compiled third-party libraries
  dist\                        the packages this script writes

usage: powershell -File tools/package-kinetic.ps1 [-Engine path	o\openmw.exe] [-Out dir] [-Deps dir] [-Zip] [-Record] [-Release]
-Release is the package players get: only KINETIC.cmd and KINETIC-Arena.cmd,
without the development/legacy launchers (KINETIC-Fight, KINETIC-Mods,
KINETIC-Arena-Proper, KINETIC-Arena-Balance, KINETIC-Fight-Reactions,
KINETIC-Fight-Catch, KINETIC-Fists-Test), which stay in non-release builds.
The package plays like the builds the user tests because the engine carries
the game's switch values (components/ragdollcore/src/playdefaults.cpp).
Rebuilding over an existing package keeps its saves and settings (config\,
userdata\, morrowind-data.txt, kinetic-switches.cfg).
#>
param(
    [string]$Engine = '',
    [string]$Out = '',
    # The compiled library bundle (a vcpkg tree: installed\x64-windows\bin, share).
    [string]$Deps = '',
    # The built launcher (build-launcher\Release) and its Qt.
    [string]$Launcher = '',
    [string]$Qt = '',
    [switch]$Zip,
    # Record every session and bookmark with B. Needs an engine built with
    # OPENMW_RAGDOLL_TEST_LUA=ON (the recorder's Lua package); the default
    # build has it off.
    [switch]$Record,
    # The package players get: no development launchers.
    [switch]$Release,
    # Where the source of this build is published (SOURCE.txt). Default: the
    # repository's "public" remote, if it has one. Without either the package
    # is marked as a local build, not for passing on.
    [string]$SourceUrl = '',
    # The published commit of this source. Default: HEAD.
    [string]$SourceCommit = 'HEAD'
)
$version = 'BETA 1.0'
$ErrorActionPreference = 'Stop'
if ($Record -and $Release) { throw '-Record needs a development engine; the release has no recorder.' }
$source = Split-Path -Parent $PSScriptRoot
if (!$Engine) { $Engine = Join-Path $source 'build\Release\openmw.exe' }
$binary = Split-Path -Parent $Engine
$buildRoot = Split-Path -Parent $binary
$commit = (& git -C $source rev-parse --short=10 $SourceCommit).Trim()
if (!$Out) { $Out = Join-Path $source ("dist\KINETIC-" + ($version -replace ' ', '-') + "-" + $commit) }
$deps = if ($Deps) { $Deps } else { Join-Path $source 'deps\vcpkg-x64-windows' }
$depsBin = Join-Path $deps 'installed\x64-windows\bin'
if (!(Test-Path $Engine)) { throw "Engine not found: $Engine (run tools/build-kinetic.ps1)" }
if (!(Test-Path $depsBin)) { throw "Compiled libraries not found: $depsBin" }

# A rebuild keeps the player's saves and settings.
# kinetic-tuning.cfg holds the options page's sliders (11-17: it was missing here).
$kept = @('config', 'userdata', 'morrowind-data.txt', 'kinetic-switches.cfg', 'kinetic-tuning.cfg', 'kinetic_combat.cfg', 'mods.cfg', 'mods.cfg.bak', 'fight-start.txt')
$stash = "$Out.keep"
# A stash left by an interrupted rebuild holds the saves: it is restored,
# never deleted (10-30: the folder was locked, the rebuild stopped with the
# saves stashed, and a rerun would have removed them).
if (Test-Path $Out) {
    New-Item -ItemType Directory -Force -Path $stash | Out-Null
    foreach ($name in $kept) {
        $path = Join-Path $Out $name
        if ((Test-Path $path) -and !(Test-Path (Join-Path $stash $name))) {
            Move-Item -LiteralPath $path -Destination (Join-Path $stash $name)
        }
    }
    # Its contents, not the folder: an Explorer window on it locks the folder.
    Get-ChildItem -LiteralPath $Out -Force | Where-Object { $kept -notcontains $_.Name } |
        Remove-Item -Recurse -Force
}
New-Item -ItemType Directory -Force -Path $Out | Out-Null
if (Test-Path $stash) {
    Get-ChildItem -LiteralPath $stash | Move-Item -Destination $Out
    Remove-Item -Recurse -Force $stash
}

# Engine, its resources and the runtime libraries.
# The compiler writes source paths into the engine's error messages, and with
# them this PC's user name: blanked in the package's copy, length for length.
function Copy-Program([string]$From, [string]$To) {
    $latin = [Text.Encoding]::GetEncoding(28591)
    $text = $latin.GetString([IO.File]::ReadAllBytes($From))
    $user = Split-Path -Leaf $env:USERPROFILE
    $blank = 'x' * $user.Length
    foreach ($slash in @('\', '/', '\\')) {
        $text = $text.Replace("${slash}Users${slash}$user$slash", "${slash}Users${slash}$blank$slash")
    }
    [IO.File]::WriteAllBytes($To, $latin.GetBytes($text))
}
Copy-Program $Engine (Join-Path $Out 'openmw.exe')
Copy-Item -Recurse -LiteralPath (Join-Path $binary 'resources') -Destination $Out
foreach ($name in @('defaults.bin', 'defaults-cs.bin', 'gamecontrollerdb.txt')) {
    $path = Join-Path $binary $name
    if (Test-Path $path) { Copy-Item -LiteralPath $path -Destination $Out }
}
# The global config: resource paths and the vanilla fallback values, no user paths.
Copy-Item -LiteralPath (Join-Path $binary 'openmw.cfg.install') -Destination (Join-Path $Out 'openmw.cfg')
Get-ChildItem -LiteralPath $binary -Filter *.dll | Copy-Item -Destination $Out
Get-ChildItem -LiteralPath $depsBin -Filter *.dll | Where-Object { !(Test-Path (Join-Path $Out $_.Name)) } |
    Copy-Item -Destination $Out
Get-ChildItem -LiteralPath (Join-Path $depsBin 'Release') -Filter *.dll -ErrorAction SilentlyContinue |
    Where-Object { !(Test-Path (Join-Path $Out $_.Name)) } | Copy-Item -Destination $Out
# Microsoft's C++ runtime, beside the engine: a fresh Windows does not have it.
$crt = Get-ChildItem -Path "$env:ProgramFiles\Microsoft Visual Studio\*\*\VC\Redist\MSVC\*\x64\Microsoft.VC*.CRT",
    "${env:ProgramFiles(x86)}\Microsoft Visual Studio\*\*\VC\Redist\MSVC\*\x64\Microsoft.VC*.CRT" -Directory -ErrorAction SilentlyContinue |
    Where-Object { $_.Parent.Parent.Name -match '^\d+(\.\d+)+$' } |
    Sort-Object { [version]$_.Parent.Parent.Name } | Select-Object -Last 1
if ($crt) { Get-ChildItem -LiteralPath $crt.FullName -Filter *.dll | Copy-Item -Destination $Out -Force }
elseif ($Release) { throw 'The C++ runtime (VC\Redist\MSVC) was not found beside Visual Studio: a release needs it.' }
else { Write-Warning 'C++ runtime not found: this package needs the Visual C++ Redistributable installed.' }
$plugins = Get-ChildItem -LiteralPath $depsBin -Directory -Filter 'osgPlugins-*' | Select-Object -First 1
if ($plugins) { Copy-Item -Recurse -LiteralPath $plugins.FullName -Destination $Out }

# OpenMW's own launcher (tools/build-kinetic.ps1 -Target launcher): the mod list
# and settings as in normal OpenMW. Its Play button starts the openmw.exe beside it.
$launcherBin = if ($Launcher) { $Launcher } else { Join-Path $source 'build-launcher\Release' }
if (!$Qt) { $Qt = Join-Path $source 'deps\qt' }
if (Test-Path (Join-Path $launcherBin 'openmw-launcher.exe')) {
    foreach ($name in @('openmw-launcher.exe', 'openmw-wizard.exe', 'openmw-navmeshtool.exe', 'openmw-iniimporter.exe')) {
        Copy-Program (Join-Path $launcherBin $name) (Join-Path $Out $name)
    }
    foreach ($name in @('Core', 'Gui', 'Network', 'OpenGL', 'OpenGLWidgets', 'Svg', 'Widgets')) {
        Copy-Item -LiteralPath (Join-Path $qt "bin\Qt6$name.dll") -Destination $Out
    }
    foreach ($plugin in @('platforms\qwindows', 'styles\qmodernwindowsstyle', 'imageformats\qsvg', 'iconengines\qsvgicon')) {
        $folder = Join-Path $Out (Split-Path -Parent $plugin)
        New-Item -ItemType Directory -Force -Path $folder | Out-Null
        Copy-Item -LiteralPath (Join-Path $qt "plugins\$plugin.dll") -Destination $folder
    }
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'package\LICENSE-QT-LGPL-3.0.txt') -Destination $Out
    $translations = Join-Path $Out 'resources\translations'
    New-Item -ItemType Directory -Force -Path $translations | Out-Null
    Copy-Item -Path (Join-Path $launcherBin 'resources\translations\*.qm') -Destination $translations
}
elseif ($Release) { throw 'openmw-launcher.exe not found: run tools/build-kinetic.ps1 -Target launcher' }
else { Write-Warning 'No launcher in this package: run tools/build-kinetic.ps1 -Target launcher' }

# Ragdoll profile and settings. The game's switch values are built into the
# engine (components/ragdollcore/src/playdefaults.cpp); ragdoll.cfg only
# overrides them, and the in-game options win over both.
$ragdoll = Join-Path $Out 'ragdoll'
Copy-Item -Recurse -LiteralPath (Join-Path $source 'files\data\ragdoll') -Destination $ragdoll
# The debug ghost's reference loops are Mixamo-derived (release audit 10-06):
# never shipped. The game runs without them.
Remove-Item -LiteralPath (Join-Path $ragdoll 'reference-loops.txt') -ErrorAction SilentlyContinue

# The options page.
$data = Join-Path $Out 'data'
New-Item -ItemType Directory -Force -Path $data | Out-Null
$manual = Join-Path $source 'scripts\data\ragdoll_manual'
Copy-Item -LiteralPath (Join-Path $manual 'kinetic_settings.lua') -Destination $data
Copy-Item -LiteralPath (Join-Path $manual 'kinetic_settings_menu.lua') -Destination $data
# Stranded NPCs go home (build 59 bookmark 18).
Copy-Item -LiteralPath (Join-Path $manual 'kinetic_stranded.lua') -Destination $data
# Other combat mods (COMPAT-01): Mercy's melee fights go to KINETIC's duel AI.
Copy-Item -LiteralPath (Join-Path $manual 'kinetic_compat_actor.lua') -Destination $data
# A drawn bow or crossbow takes its ammunition from the pack (user 11-14).
Copy-Item -LiteralPath (Join-Path $manual 'kinetic_ammo.lua') -Destination $data
# The brass reticle (user 10-30: the crosshair in a normal playthrough): its
# feed, its player script, the reticle itself and its textures.
Copy-Item -LiteralPath (Join-Path $manual 'kinetic_hud_global.lua') -Destination $data
Copy-Item -LiteralPath (Join-Path $manual 'kinetic_hud_player.lua') -Destination $data
Copy-Item -LiteralPath (Join-Path $source 'scripts\data\ragdoll_hub\kinetic_reticle.lua') -Destination $data
Copy-Item -LiteralPath (Join-Path $source 'scripts\data\ragdoll_hub\kinetic_sigil.lua') -Destination $data
# The debug overlay (user 12-16: inputs, weight on each foot, momentum): F7, off by default.
Copy-Item -LiteralPath (Join-Path $manual 'kinetic_overlay.lua') -Destination $data
New-Item -ItemType Directory -Force -Path (Join-Path $data 'textures') | Out-Null
Get-ChildItem -LiteralPath (Join-Path $manual 'textures') -Filter 'kinetic_brass_*.png' |
    Copy-Item -Destination (Join-Path $data 'textures')
Copy-Item -Recurse -LiteralPath (Join-Path $manual 'l10n') -Destination $data
$scripts = "MENU: kinetic_settings_menu.lua`nPLAYER: kinetic_settings.lua`nGLOBAL: kinetic_stranded.lua`nGLOBAL: kinetic_hud_global.lua`nPLAYER: kinetic_hud_player.lua`nPLAYER: kinetic_overlay.lua`nNPC: kinetic_compat_actor.lua`nPLAYER: kinetic_ammo.lua`n"
# -Record (user 10-31: bookmarks in the playthrough): every session is recorded
# into <workspace>\runtime-GAME-manual-playthrough-*, like the hub's, and B
# bookmarks a moment with a note. Needs a development engine (the recorder's Lua
# package is OPENMW_RAGDOLL_TEST_LUA only).
if ($Record) {
    Copy-Item -LiteralPath (Join-Path $manual 'kinetic_bookmark.lua') -Destination $data
    $scripts += "PLAYER: kinetic_bookmark.lua`n"
    $recordings = Join-Path $source 'recordings'
    New-Item -ItemType Directory -Force -Path $recordings | Out-Null
    [IO.File]::WriteAllText((Join-Path $Out 'recordings.txt'), "$recordings`r`n", [Text.Encoding]::ASCII)
}
else { Remove-Item -LiteralPath (Join-Path $Out 'recordings.txt') -ErrorAction SilentlyContinue }
[IO.File]::WriteAllText((Join-Path $data 'kinetic.omwscripts'), $scripts, [Text.UTF8Encoding]::new($false))

# cmd.exe needs CRLF (an LF-only batch file can miss its goto labels).
$launcher = (Get-Content -Raw (Join-Path $PSScriptRoot 'package\KINETIC.cmd')) -replace "`r?`n", "`r`n"
[IO.File]::WriteAllText((Join-Path $Out 'KINETIC.cmd'), $launcher, [Text.Encoding]::ASCII)
# The arena (Colosseum Duel Arena with F8 menu & stage switcher).
$arena = (Get-Content -Raw (Join-Path $PSScriptRoot 'package\KINETIC-Arena.cmd')) -replace "`r?`n", "`r`n"
[IO.File]::WriteAllText((Join-Path $Out 'KINETIC-Arena.cmd'), $arena, [Text.Encoding]::ASCII)
# Development & legacy launchers: omitted from -Release packages so players
# only see KINETIC.cmd and KINETIC-Arena.cmd.
if (!$Release) {
    foreach ($name in @('KINETIC-Arena-Proper.cmd', 'KINETIC-Fight.cmd', 'KINETIC-Mods.cmd',
            'KINETIC-Fight-Catch.cmd', 'KINETIC-Fight-Reactions.cmd', 'KINETIC-Arena-Balance.cmd',
            'KINETIC-Fists-Test.cmd')) {
        $text = (Get-Content -Raw (Join-Path $PSScriptRoot "package\$name")) -replace "`r?`n", "`r`n"
        [IO.File]::WriteAllText((Join-Path $Out $name), $text, [Text.Encoding]::ASCII)
    }
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'package\import-mods.ps1') -Destination $Out
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'package\fists-start.txt') -Destination $Out
    if (!(Test-Path -LiteralPath (Join-Path $Out 'fight-start.txt'))) {
        Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'package\fight-start.txt') -Destination $Out
    }
}
$arenaData = Join-Path $Out 'data-arena'
if (Test-Path -LiteralPath $arenaData) { Remove-Item -Recurse -Force -LiteralPath $arenaData }
New-Item -ItemType Directory -Force -Path (Join-Path $arenaData 'meshes') | Out-Null
Copy-Item -Path (Join-Path $source 'scripts\data\kinetic_arena\*') -Destination $arenaData
Copy-Item -LiteralPath (Join-Path $manual 'ragdoll_test_area.omwaddon') -Destination $arenaData
Copy-Item -LiteralPath (Join-Path $manual 'meshes\ragdoll_test_floor.osgt') -Destination (Join-Path $arenaData 'meshes')
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'package\README.txt') -Destination $Out
[IO.File]::WriteAllText((Join-Path $Out 'VERSION.txt'), "KINETIC $version, source commit $commit`n", [Text.UTF8Encoding]::new($false))

# Licences (GPL-3.0, release audit 10-06): the licence, every third-party
# component's own copyright text (verbatim from the dependency bundle and the
# fetched sources, not retyped), and where this build's source is.
Copy-Item -LiteralPath (Join-Path $source 'LICENSE') -Destination (Join-Path $Out 'LICENSE.txt')
$notices = @('KINETIC third-party notices', '==========================', '',
    'KINETIC is free software under the GNU General Public License version 3 (LICENSE.txt).',
    'It is a modified version of OpenMW (https://openmw.org, GPL-3.0) that includes the OpenMW',
    'Jolt physics merge request 3919. KINETIC is not an official OpenMW release and is not',
    'endorsed by the OpenMW project. Morrowind, The Elder Scrolls and Bethesda are trademarks',
    'of ZeniMax Media Inc.; KINETIC contains no Morrowind game data.', '',
    'Source code: SOURCE.txt. The components below keep their own licences; their texts follow.', '')
$licenceFiles = @()
Get-ChildItem -LiteralPath (Join-Path $deps 'installed\x64-windows\share') -Directory | Sort-Object Name | ForEach-Object {
    $copyright = Join-Path $_.FullName 'copyright'
    if (Test-Path $copyright) { $licenceFiles += [pscustomobject]@{ Name = $_.Name; Path = $copyright } }
}
# The sources CMake fetched for this build.
$fetchedRoot = Join-Path $buildRoot 'extern\fetched'
$fetched = [ordered]@{
    'JoltPhysics' = Join-Path $fetchedRoot 'joltphysics\LICENSE'
    'RecastNavigation' = Join-Path $fetchedRoot 'recastnavigation\License.txt'
    'yaml-cpp' = Join-Path $fetchedRoot 'yaml-cpp\LICENSE'
}
foreach ($name in $fetched.Keys) {
    if (Test-Path $fetched[$name]) { $licenceFiles += [pscustomobject]@{ Name = $name; Path = $fetched[$name] } }
    else { Write-Warning "Licence text missing for $name ($($fetched[$name]))" }
}
Get-ChildItem -LiteralPath (Join-Path $source 'extern') -Recurse -Depth 2 -File |
    Where-Object { $_.Name -match '^(LICEN[CS]E|COPYING)' } | ForEach-Object {
        $licenceFiles += [pscustomobject]@{ Name = $_.Directory.Name; Path = $_.FullName }
    }
if (Test-Path (Join-Path $Out 'Qt6Core.dll')) {
    $notices += ('=' * 78), 'Qt 6.8.3', ('=' * 78),
        'Copyright (C) The Qt Company Ltd. and other contributors. The launcher uses the Qt',
        'libraries (Qt6*.dll and their plugins), unmodified and dynamically linked, under the',
        'GNU Lesser General Public License version 3 (LICENSE-QT-LGPL-3.0.txt)',
        '(it adds permissions to the GNU GPL version 3, LICENSE.txt). You may replace these files',
        'with your own build of Qt. Source: https://download.qt.io/archive/qt/6.8/6.8.3/', ''
}
foreach ($file in $licenceFiles) {
    $notices += ('=' * 78), $file.Name, ('=' * 78), (Get-Content -Raw -LiteralPath $file.Path), ''
}
[IO.File]::WriteAllText((Join-Path $Out 'THIRD-PARTY-NOTICES.txt'), ($notices -join "`r`n"), [Text.UTF8Encoding]::new($false))
if (!$SourceUrl) { $SourceUrl = ((& git -C $source config --get remote.public.url) | Out-String).Trim() -replace '\.git$', '' }
$fullCommit = (& git -C $source rev-parse $SourceCommit).Trim()
$dirty = [bool](& git -C $source status --porcelain --untracked-files=no)
if ($SourceUrl) {
    $tag = (& git -C $source tag --points-at $SourceCommit) | Select-Object -First 1
    $sourceText = @("KINETIC $version source code (GPL-3.0)", '',
        "Repository: $SourceUrl", "Commit: $fullCommit",
        "Tag: $(if ($tag) { $tag } else { '(none)' })", '',
        'The same source is available on request for three years from the release date.')
}
else {
    # No published source: a build for the developer's own machine.
    $sourceText = @("KINETIC $version source code (GPL-3.0)", '',
        'A local build. Its source has not been published:',
        "Commit: $fullCommit$(if ($dirty) { ' (with uncommitted changes)' } else { '' })", '',
        'Before passing this package on, publish the source and repackage with -SourceUrl.')
    Write-Warning 'No source URL: packaged as a local build (see SOURCE.txt).'
}
[IO.File]::WriteAllText((Join-Path $Out 'SOURCE.txt'), ($sourceText -join "`r`n") + "`r`n", [Text.UTF8Encoding]::new($false))

$size = (Get-ChildItem -Recurse -File $Out | Measure-Object Length -Sum).Sum / 1MB
Write-Output ("Package: {0} ({1:N0} MB)" -f $Out, $size)
if ($Zip) {
    $zipPath = "$Out.zip"
    if (Test-Path $zipPath) { Remove-Item -Force $zipPath }
    # Never the player's own saves, settings and logs (a zip of a played folder had them).
    $own = @('config', 'userdata', 'morrowind-data.txt')
    Get-ChildItem -LiteralPath $Out | Where-Object { $own -notcontains $_.Name } |
        Compress-Archive -DestinationPath $zipPath
    Write-Output "Zip: $zipPath"
}
