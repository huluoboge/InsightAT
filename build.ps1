# Windows local build entry point.
#   .\build.ps1              Build the C++ command-line tools
#   .\build.ps1 gui          Build the desktop GUI and launchers
#   .\build.ps1 run-gui      Launch the already-built desktop GUI
#   .\build.ps1 package      Build one Windows zip containing GUI + Viewer + CLI
#   .\build.ps1 release      Same as package; Windows releases are native, not Docker
[CmdletBinding()]
param(
  [Parameter(Position = 0)]
  [ValidateSet('cli', 'gui', 'run-gui', 'package', 'release', 'help', '-h', '--help')]
  [string]$Command = 'cli'
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$BuildDir = if ($env:INSIGHTAT_BUILD_DIR) { $env:INSIGHTAT_BUILD_DIR } else { Join-Path $Root 'build' }
$ReleaseDir = Join-Path $BuildDir 'Release'
$Triplet = if ($env:VCPKG_DEFAULT_TRIPLET) { $env:VCPKG_DEFAULT_TRIPLET } else { 'x64-windows-release' }
$OverlayTriplets = Join-Path $Root 'packaging\windows\triplets'
$Jobs = if ($env:INSIGHTAT_BUILD_JOBS) { $env:INSIGHTAT_BUILD_JOBS } elseif ($env:NUMBER_OF_PROCESSORS) { $env:NUMBER_OF_PROCESSORS } else { '4' }

function Write-Info([string]$Message) {
  Write-Host "[InsightAT] $Message"
}

function Fail([string]$Message) {
  Write-Error $Message
  exit 1
}

function Get-CommandPath([string]$Name) {
  $cmd = Get-Command $Name -ErrorAction SilentlyContinue
  if ($cmd) { return $cmd.Source }
  return $null
}

function Assert-Windows {
  if ($env:OS -ne 'Windows_NT') {
    Fail 'build.ps1 is the Windows entry point. On Linux use ./build.sh.'
  }
}

function Find-VsWhere {
  $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
  if (Test-Path $vswhere) { return $vswhere }
  return $null
}

function Assert-VisualStudio {
  $vswhere = Find-VsWhere
  if (-not $vswhere) {
    Fail 'Visual Studio 2022 with the C++ toolchain was not found. Install VS 2022, then run .\build.ps1 again.'
  }
  $install = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
  if (-not $install) {
    Fail 'Visual Studio 2022 C++ tools were not found. Install the Desktop development with C++ workload.'
  }
  Write-Info "Visual Studio: $install"
}

function Find-VcpkgRoot {
  $candidates = @(
    $env:VCPKG_ROOT,
    'C:\vcpkg',
    (Join-Path $env:USERPROFILE 'vcpkg')
  ) | Where-Object { $_ }
  foreach ($candidate in $candidates) {
    $toolchain = Join-Path $candidate 'scripts\buildsystems\vcpkg.cmake'
    if (Test-Path $toolchain) { return (Resolve-Path $candidate).Path }
  }
  return $null
}

function Find-CudaRoot {
  if ($env:INSIGHTAT_WINDOWS_CUDA -eq 'OFF') { return $null }
  $candidates = @(
    $env:CUDA_PATH,
    'C:\Program Files\NVIDIA GPU Computing Toolkit\CUDA\v12.8',
    'C:\Program Files\NVIDIA GPU Computing Toolkit\CUDA\v12.6'
  ) | Where-Object { $_ }
  foreach ($candidate in $candidates) {
    if (Test-Path (Join-Path $candidate 'bin\nvcc.exe')) {
      return (Resolve-Path $candidate).Path
    }
  }
  return $null
}

function Get-VcpkgInstalledBin {
  $roots = @()
  if ($env:VCPKG_INSTALLED_DIR) { $roots += $env:VCPKG_INSTALLED_DIR }
  $roots += (Join-Path $BuildDir 'vcpkg_installed')
  if ($env:VCPKG_ROOT) { $roots += (Join-Path $env:VCPKG_ROOT 'installed') }
  foreach ($root in $roots) {
    $bin = Join-Path $root "$Triplet\bin"
    if (Test-Path $bin) { return $bin }
  }
  return $null
}

function Copy-RuntimeDlls {
  $bin = Get-VcpkgInstalledBin
  if (-not $bin) {
    Write-Info 'No vcpkg runtime bin directory found; CLI DLLs were not copied next to the executables.'
    return
  }
  Write-Info "Copying vcpkg runtime DLLs from $bin"
  Copy-Item (Join-Path $bin '*.dll') $ReleaseDir -Force -ErrorAction SilentlyContinue
}

function Copy-RuntimeData {
  $src = Join-Path $Root 'data'
  if (-not (Test-Path $src)) { return }
  $dest = Join-Path $ReleaseDir 'data'
  if (Test-Path $dest) { Remove-Item $dest -Recurse -Force }
  Copy-Item $src $dest -Recurse -Force
}

function Invoke-CliBuild {
  Assert-Windows
  Assert-VisualStudio

  if (-not (Get-CommandPath 'cmake')) {
    Fail 'CMake was not found on PATH. Install CMake, then run .\build.ps1 again.'
  }

  $vcpkgRoot = Find-VcpkgRoot
  if (-not $vcpkgRoot) {
    Fail 'vcpkg was not found. Set VCPKG_ROOT to a vcpkg checkout, or install it to C:\vcpkg.'
  }
  $env:VCPKG_ROOT = $vcpkgRoot
  Write-Info "vcpkg: $vcpkgRoot"

  $cudaRoot = Find-CudaRoot
  $cmakeArgs = @(
    '-S', $Root,
    '-B', $BuildDir,
    '-G', 'Visual Studio 17 2022',
    '-A', 'x64',
    "-DCMAKE_TOOLCHAIN_FILE=$vcpkgRoot/scripts/buildsystems/vcpkg.cmake",
    "-DVCPKG_TARGET_TRIPLET=$Triplet",
    "-DVCPKG_OVERLAY_TRIPLETS=$OverlayTriplets",
    '-DVCPKG_MANIFEST_MODE=ON',
    "-DVCPKG_MANIFEST_DIR=$Root",
    '-DCMAKE_BUILD_TYPE=Release'
  )
  if ($env:VCPKG_INSTALLED_DIR) {
    $cmakeArgs += "-DVCPKG_INSTALLED_DIR=$($env:VCPKG_INSTALLED_DIR)"
  }

  if ($cudaRoot) {
    $nvcc = Join-Path $cudaRoot 'bin\nvcc.exe'
    $env:CUDA_PATH = $cudaRoot
    Write-Info "CUDA toolkit: $cudaRoot"
    $cmakeArgs += @(
      "-DCMAKE_CUDA_COMPILER=$nvcc",
      "-DCUDAToolkit_ROOT=$cudaRoot",
      '-DCMAKE_CUDA_ARCHITECTURES=60-virtual;61-virtual;70-virtual;75-virtual;80-virtual;86-virtual;89-virtual;90-virtual;120-virtual',
      '-DSIFTGPU_ENABLE_CUDA=ON',
      '-DINSIGHTAT_ENABLE_SIFTGPU=ON'
    )
  } else {
    Write-Info 'CUDA toolkit not found; configuring the GLSL/SiftGPU fallback.'
    $cmakeArgs += @(
      '-DCMAKE_DISABLE_FIND_PACKAGE_CUDAToolkit=TRUE',
      '-DSIFTGPU_ENABLE_CUDA=OFF',
      '-DINSIGHTAT_ENABLE_SIFTGPU=ON'
    )
  }

  Write-Info "Configuring in $BuildDir"
  & cmake @cmakeArgs
  if ($LASTEXITCODE -ne 0) { Fail 'CMake configuration failed.' }

  Write-Info 'Building CLI tools'
  & cmake --build $BuildDir --config Release --parallel $Jobs
  if ($LASTEXITCODE -ne 0) { Fail 'CLI build failed.' }

  if (-not (Test-Path (Join-Path $ReleaseDir 'isat_sfm.exe'))) {
    Fail "CLI binaries were not found under $ReleaseDir"
  }

  Copy-RuntimeDlls
  Copy-RuntimeData

  Write-Info 'CLI binaries:'
  Get-ChildItem -Path $ReleaseDir -Filter 'isat_*.exe' | ForEach-Object {
    Write-Host "  $($_.Name)"
  }
}

function Assert-NodeTools {
  if (-not (Get-CommandPath 'node') -or -not (Get-CommandPath 'npm')) {
    Fail 'GUI build needs Node.js and npm. Install Node.js, then run .\build.ps1 gui again.'
  }
}

function Sync-ElectronVersion {
  $version = (Get-Content -Raw (Join-Path $Root 'VERSION')).Trim()
  if (-not $version) { Fail 'VERSION file is empty.' }
  $nodeScript = @'
const fs = require("fs");
const packagePath = process.argv[1];
const lockPath = process.argv[2];
const version = process.argv[3];
const pkg = JSON.parse(fs.readFileSync(packagePath, "utf8"));
const lock = JSON.parse(fs.readFileSync(lockPath, "utf8"));
if (pkg.version !== version) {
  pkg.version = version;
  fs.writeFileSync(packagePath, `${JSON.stringify(pkg, null, 2)}\n`);
}
if (lock.version !== version) lock.version = version;
if (lock.packages && lock.packages[""] && lock.packages[""].version !== version) {
  lock.packages[""].version = version;
}
fs.writeFileSync(lockPath, `${JSON.stringify(lock, null, 2)}\n`);
'@
  foreach ($app in @('sfm-gui', 'sfm-viewer')) {
    & node -e $nodeScript (Join-Path $Root "$app\package.json") (Join-Path $Root "$app\package-lock.json") $version
    if ($LASTEXITCODE -ne 0) { Fail "Failed to sync $app version." }
  }
}

function Install-ElectronApp([string]$AppDir, [string]$Label) {
  Write-Info "npm ci ($Label)"
  Push-Location $AppDir
  try {
    $attempt = 1
    $maxAttempts = 3
    while ($true) {
      & npm ci --fetch-retries=5 --fetch-retry-mintimeout=20000 --fetch-retry-maxtimeout=120000 --fetch-timeout=300000
      if ($LASTEXITCODE -eq 0) { break }
      if ($attempt -ge $maxAttempts) { Fail "$Label dependency installation failed." }
      $attempt += 1
      Start-Sleep -Seconds ($attempt - 1)
    }
    & node (Join-Path $Root 'sfm-gui\scripts\ensure-electron.js')
    if ($LASTEXITCODE -ne 0) { Fail "$Label Electron runtime setup failed." }
    & npm run check
    if ($LASTEXITCODE -ne 0) { Fail "$Label syntax check failed." }
  } finally {
    Pop-Location
  }
}

function Invoke-ElectronBuilder([string]$AppDir, [string[]]$BuilderArgs) {
  Push-Location $AppDir
  try {
    $attempt = 1
    $maxAttempts = 3
    while ($true) {
      Write-Info "electron-builder attempt $attempt/$maxAttempts ($AppDir)"
      & npx electron-builder --config electron-builder.config.cjs @BuilderArgs
      if ($LASTEXITCODE -eq 0) { break }
      if ($attempt -ge $maxAttempts) { Fail "electron-builder failed in $AppDir" }
      Start-Sleep -Seconds ($attempt * 2)
      $attempt += 1
    }
  } finally {
    Pop-Location
  }
}

function Stage-CliForElectron {
  $staging = Join-Path $BuildDir 'staging\bin'
  if (Test-Path $staging) { Remove-Item $staging -Recurse -Force }
  New-Item -ItemType Directory -Path $staging | Out-Null
  Get-ChildItem -Path $ReleaseDir -Filter 'isat_*.exe' -File | Copy-Item -Destination $staging -Force
  Get-ChildItem -Path $ReleaseDir -Filter '*.dll' -File -ErrorAction SilentlyContinue |
    Copy-Item -Destination $staging -Force
  $data = Join-Path $ReleaseDir 'data'
  if (Test-Path $data) {
    Copy-Item $data (Join-Path $staging 'data') -Recurse -Force
  }
}

function Write-LocalLaunchers {
  $guiCmd = Join-Path $BuildDir 'isat_sfm_gui.cmd'
  $viewerCmd = Join-Path $BuildDir 'isat_sfm_viewer.cmd'
  @"
@echo off
setlocal
set "HERE=%~dp0"
set "ISAT_BIN_DIR=%HERE%Release"
set "APP=%HERE%sfm-gui\win-unpacked\isat_sfm_gui.exe"
if not exist "%APP%" (
  echo GUI app not found. Build it first with: .\build.ps1 gui
  exit /b 1
)
"%APP%" %*
"@ | Set-Content -Path $guiCmd -Encoding ASCII

  @"
@echo off
setlocal
set "HERE=%~dp0"
set "APP=%HERE%sfm-viewer\win-unpacked\isat_sfm_viewer.exe"
if not exist "%APP%" (
  echo Viewer app not found. Build it first with: .\build.ps1 gui
  exit /b 1
)
"%APP%" %*
"@ | Set-Content -Path $viewerCmd -Encoding ASCII

  Write-Info "GUI launcher:    $guiCmd"
  Write-Info "Viewer launcher: $viewerCmd"
}

function Invoke-GuiBuild([string]$Target) {
  Assert-NodeTools
  Invoke-CliBuild
  $env:ISAT_BIN_DIR = $ReleaseDir
  Sync-ElectronVersion
  Stage-CliForElectron
  Install-ElectronApp (Join-Path $Root 'sfm-viewer') 'sfm-viewer'
  Install-ElectronApp (Join-Path $Root 'sfm-gui') 'sfm-gui'
  Invoke-ElectronBuilder (Join-Path $Root 'sfm-viewer') @('--win', $Target)
  Invoke-ElectronBuilder (Join-Path $Root 'sfm-gui') @('--win', $Target)
  if ($Target -eq 'dir') {
    Write-LocalLaunchers
  }
}

function Get-ProjectVersion {
  return (Get-Content -Raw (Join-Path $Root 'VERSION')).Trim()
}

function Invoke-Package {
  $version = Get-ProjectVersion
  $cudaTag = if (Find-CudaRoot) { 'cuda12.8' } else { 'nocuda' }
  $outDir = Join-Path $BuildDir 'packages\windows'
  New-Item -ItemType Directory -Force -Path $outDir | Out-Null

  Invoke-GuiBuild 'dir'

  $zipName = "InsightAT-desktop-$version-$cudaTag-windows-x64.zip"
  $env:INSIGHTAT_ZIP_NAME = Join-Path $outDir $zipName
  & (Join-Path $Root 'packaging\windows\package.ps1')
  if ($LASTEXITCODE -ne 0) { Fail 'Windows packaging failed.' }

  Write-Info "Windows package: $outDir"
  Get-ChildItem $outDir | ForEach-Object { Write-Host "  $($_.Name)" }
}

function Invoke-RunGui {
  $launcher = Join-Path $BuildDir 'isat_sfm_gui.cmd'
  $unpacked = Join-Path $BuildDir 'sfm-gui\win-unpacked\isat_sfm_gui.exe'
  if (Test-Path $launcher) {
    & $launcher
    return
  }
  if (Test-Path $unpacked) {
    $env:ISAT_BIN_DIR = $ReleaseDir
    & $unpacked
    return
  }
  Fail 'Build the GUI first with: .\build.ps1 gui'
}

function Show-Help {
  @"
Usage: .\build.ps1 [command]

  cli      Build C++ command-line tools (default)
  gui      Build desktop GUI + Viewer executables under .\build\
  run-gui  Launch the already-built desktop GUI
  package  Build one Windows zip containing GUI + Viewer + CLI under .\build\packages\windows\
  release  Same as package. Windows releases use the native windows-2022 toolchain.
  help     Show this help

CLI binaries are placed under .\build\Release\.
GUI launchers are placed under .\build\.
"@ | Write-Host
}

switch ($Command) {
  'cli' { Invoke-CliBuild }
  'gui' { Invoke-GuiBuild 'dir' }
  'run-gui' { Invoke-RunGui }
  'package' { Invoke-Package }
  'release' {
    Write-Info 'Windows has no Docker release image. Building the native Windows package instead.'
    Invoke-Package
  }
  default { Show-Help }
}
