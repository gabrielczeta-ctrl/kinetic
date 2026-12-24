<#
Configures and builds KINETIC inside this project folder.

  deps\vcpkg-x64-windows\   the compiled third-party libraries (a vcpkg tree; not in git)
  build\                    CMake's build tree; the engine is build\Release\openmw.exe
  build-test\               the same with -TestLua, for the in-game suites

The other sources (Jolt, RecastNavigation, yaml-cpp, SQLite, GoogleTest) are
fetched by CMake on the first configure, pinned by hash in extern/CMakeLists.txt.

usage: powershell -File tools/build-kinetic.ps1 [-Target game|tests|all|launcher] [-Jobs 8] [-Reconfigure] [-TestLua]
  game    openmw.exe (the default)
  tests   ragdollcore-tests, built and run
  all     both
  launcher  openmw-launcher.exe, its wizard and the navmesh tool, in build-launcher\
            (needs Qt 6.8 for MSVC in deps\qt)
Then: powershell -File tools/package-kinetic.ps1
#>
param(
    [ValidateSet('game', 'tests', 'all', 'launcher')]
    [string]$Target = 'game',
    # Compilers per project. A full build needs about 1 GB of memory each.
    [ValidateRange(1, 64)]
    [int]$Jobs = 8,
    # Configure again from nothing (after changing the options below).
    [switch]$Reconfigure,
    # The development Lua packages (openmw.ragdolltest, the session recorder),
    # built in a tree of their own, build-test\ (engine
    # build-test\Release\openmw.exe): the in-game suites need them and the
    # build players get must not have them, and switching one tree between
    # the two cost a 25-minute rebuild each way. Off: build\, the players' build.
    [switch]$TestLua
)
$ErrorActionPreference = 'Stop'
$source = Split-Path -Parent $PSScriptRoot
$build = Join-Path $source $(if ($Target -eq 'launcher') { 'build-launcher' } elseif ($TestLua) { 'build-test' } else { 'build' })
# The launcher has a tree of its own: turning Qt on in build\ would reconfigure the game.
$launcherOptions = @()
if ($Target -eq 'launcher') {
    $qt = Join-Path $source 'deps\qt'
    if (!(Test-Path (Join-Path $qt 'lib\cmake\Qt6'))) { throw "Qt 6 not found: $qt" }
    $launcherOptions = @("-DCMAKE_PREFIX_PATH=$qt", '-DBUILD_LAUNCHER=ON', '-DBUILD_WIZARD=ON', '-DBUILD_OPENMW=OFF',
        '-DBUILD_COMPONENTS_TESTS=OFF', '-DDEPLOY_QT_TRANSLATIONS=ON')
}
$deps = Join-Path $source 'deps\vcpkg-x64-windows'
$prefix = Join-Path $deps 'installed\x64-windows'
$toolchain = Join-Path $deps 'scripts\buildsystems\vcpkg.cmake'
if (!(Test-Path $toolchain)) { throw "Compiled libraries not found: $deps" }
# Reusable MSBuild worker nodes keep files locked after a build.
$env:MSBUILDDISABLENODEREUSE = '1'

# One build at a time: several sessions share this build folder, and two
# MSBuild runs in it fail on each other's locked files. A second caller waits.
$buildMutex = New-Object System.Threading.Mutex($false, 'KineticCombatSystemBuild')
$buildMutexHeld = $false
try {
try { $buildMutexHeld = $buildMutex.WaitOne([TimeSpan]::FromMinutes(90)) }
catch [System.Threading.AbandonedMutexException] { $buildMutexHeld = $true }
if (!$buildMutexHeld) { throw 'Another build has held the build folder for 90 minutes.' }

$cache = Join-Path $build 'CMakeCache.txt'
if ($Reconfigure -and (Test-Path $cache)) { Remove-Item -LiteralPath $cache -Force }
if (!(Test-Path $cache)) {
    # CMAKE_BUILD_TYPE=Release makes the toolchain pick the release libraries
    # for the packages found without a CMake config (FFmpeg, OpenAL); without
    # it a multi-config generator finds the debug ones first.
    & cmake -S $source -B $build -G 'Visual Studio 17 2022' -A x64 `
        "-DCMAKE_TOOLCHAIN_FILE=$toolchain" -DVCPKG_TARGET_TRIPLET=x64-windows -DCMAKE_BUILD_TYPE=Release `
        -DBUILD_OPENMW=ON -DBUILD_OPENCS=OFF -DBUILD_LAUNCHER=OFF -DBUILD_WIZARD=OFF -DBUILD_BENCHMARKS=OFF `
        -DBUILD_COMPONENTS_TESTS=ON -DBUILD_OPENMW_TESTS=OFF `
        -DOPENMW_RAGDOLL_DEV_API=ON "-DOPENMW_RAGDOLL_TEST_LUA=$(if ($TestLua) { 'ON' } else { 'OFF' })" `
        -DUSE_LUAJIT=ON "-DLuaJit_INCLUDE_DIR=$(Join-Path $prefix 'include\luajit')" `
        "-DLuaJit_LIBRARY=$(Join-Path $prefix 'lib\lua51.lib')" `
        -DOPENMW_USE_SYSTEM_YAML_CPP=OFF -DYAML_CPP_STATIC=ON -DOPENMW_USE_SYSTEM_GOOGLETEST=OFF `
        -DOPENMW_USE_SYSTEM_RECASTNAVIGATION=OFF -DRECASTNAVIGATION_STATIC=ON -DOPENMW_USE_SYSTEM_SQLITE3=OFF @launcherOptions
    if ($LASTEXITCODE -ne 0) { throw "Configure failed ($LASTEXITCODE)." }
}

function Build([string]$Name) {
    & cmake --build $build --config Release --parallel 2 --target $Name -- /nr:false /p:LinkIncremental=false `
        /p:MultiProcessorCompilation=true "/p:CL_MPCount=$Jobs" /v:minimal
    if ($LASTEXITCODE -ne 0) { throw "Building $Name failed ($LASTEXITCODE)." }
}

if ($Target -in @('tests', 'all')) {
    Build 'ragdollcore-tests'
    & (Join-Path $build 'Release\ragdollcore-tests.exe') --gtest_brief=1
    if ($LASTEXITCODE -ne 0) { throw "ragdollcore-tests failed ($LASTEXITCODE)." }
}
if ($Target -in @('game', 'all')) {
    Build 'openmw'
    Write-Output "Engine: $(Join-Path $build 'Release\openmw.exe')"
}
if ($Target -eq 'launcher') {
    foreach ($name in @('openmw-launcher', 'openmw-wizard', 'openmw-navmeshtool', 'openmw-iniimporter')) { Build $name }
    Write-Output "Launcher: $(Join-Path $build 'Release\openmw-launcher.exe')"
}
}
finally {
    if ($buildMutexHeld) { $buildMutex.ReleaseMutex() }
    $buildMutex.Dispose()
}
