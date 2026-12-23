# Assemble one Windows zip containing the GUI, Viewer, and CLI tools.
#
# Env (set by CI or caller):
#   GITHUB_WORKSPACE / repo root (default: parent of packaging/)
#   VCPKG_ROOT, VCPKG_DEFAULT_TRIPLET
#   INSIGHTAT_ZIP_NAME  — output zip file name or absolute path
#   CUDA_PATH           — optional, written into build-info.json

param([switch]$StageOnly)

$ErrorActionPreference = "Stop"

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$RepoRoot = if ($env:GITHUB_WORKSPACE) { $env:GITHUB_WORKSPACE } else {
  (Resolve-Path (Join-Path $ScriptDir "..\..")).Path
}

$release_dir = Join-Path $RepoRoot "build\Release"
$gui_unpacked = Join-Path $RepoRoot "build\sfm-gui\win-unpacked"
$stage_dir = Join-Path $RepoRoot "build\windows-package"
$zip_name = if ($env:INSIGHTAT_ZIP_NAME) { $env:INSIGHTAT_ZIP_NAME } else {
  "InsightAT-Windows.zip"
}
$zip_path = if ([System.IO.Path]::IsPathRooted($zip_name)) {
  $zip_name
} else {
  Join-Path $RepoRoot $zip_name
}
$zip_parent = Split-Path -Parent $zip_path
if ($zip_parent -and -not (Test-Path $zip_parent)) {
  New-Item -ItemType Directory -Force -Path $zip_parent | Out-Null
}

$package_name = [System.IO.Path]::GetFileNameWithoutExtension($zip_path)
if (-not $package_name) { $package_name = "InsightAT-Windows" }
$package_root = Join-Path $stage_dir $package_name

if (-not (Test-Path $release_dir)) {
  Write-Error "Release output directory not found: $release_dir"
  exit 1
}
if (-not (Test-Path (Join-Path $gui_unpacked "isat_sfm_gui.exe"))) {
  Write-Error "Packaged GUI was not found: $gui_unpacked\isat_sfm_gui.exe"
  exit 1
}
if (-not (Test-Path (Join-Path $gui_unpacked "sfm-viewer-app\isat_sfm_viewer.exe"))) {
  Write-Error "Bundled Viewer was not found: $gui_unpacked\sfm-viewer-app\isat_sfm_viewer.exe"
  exit 1
}

$required = @(
  "isat_project.exe",
  "isat_sfm.exe",
  "isat_extract.exe",
  "isat_match.exe"
)
foreach ($name in $required) {
  $path = Join-Path $release_dir $name
  if (-not (Test-Path $path)) {
    Write-Error "Required Windows executable was not built: $path"
    exit 1
  }
}

Remove-Item $stage_dir -Recurse -Force -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Path $package_root | Out-Null
Copy-Item (Join-Path $gui_unpacked "*") $package_root -Recurse -Force

$bin_dir = Join-Path $package_root "bin"
New-Item -ItemType Directory -Path $bin_dir | Out-Null
Get-ChildItem -Path $release_dir -Filter "isat_*.exe" -File |
  Copy-Item -Destination $bin_dir -Force
Get-ChildItem -Path $release_dir -Filter "*.dll" -File -ErrorAction SilentlyContinue |
  Copy-Item -Destination $bin_dir -Force
if (Test-Path (Join-Path $release_dir "data")) {
  Copy-Item (Join-Path $release_dir "data") (Join-Path $bin_dir "data") -Recurse -Force
} elseif (Test-Path (Join-Path $RepoRoot "data")) {
  Copy-Item (Join-Path $RepoRoot "data") (Join-Path $bin_dir "data") -Recurse -Force
}

$triplet = if ($env:VCPKG_DEFAULT_TRIPLET) { $env:VCPKG_DEFAULT_TRIPLET } else { "x64-windows-release" }
$vcpkg_bins = @()
if ($env:VCPKG_INSTALLED_DIR) {
  $vcpkg_bins += Join-Path $env:VCPKG_INSTALLED_DIR "$triplet\bin"
}
$vcpkg_bins += Join-Path $RepoRoot "build\vcpkg_installed\$triplet\bin"
if ($env:VCPKG_ROOT) {
  $vcpkg_bins += Join-Path $env:VCPKG_ROOT "installed\$triplet\bin"
}
$search_dirs = @($release_dir)
foreach ($triplet_bin in $vcpkg_bins) {
  if (Test-Path $triplet_bin) {
    # Copy only DLLs that the packaged CLI actually depends on. Copying every
    # vcpkg DLL inflates the zip past GitHub Releases' 2 GiB asset limit.
    $search_dirs += $triplet_bin
    break
  }
}
if ($env:CUDA_PATH) {
  $search_dirs += (Join-Path $env:CUDA_PATH "bin")
}
$project_dll_dirs = @(
  (Join-Path $RepoRoot "build\third_party\popsift\Windows-AMD64\Release"),
  (Join-Path $RepoRoot "build\third_party\popsift\Windows-AMD64")
)
foreach ($dir in $project_dll_dirs) {
  if (Test-Path $dir) {
    Copy-Item (Join-Path $dir "*.dll") $bin_dir -Force -ErrorAction SilentlyContinue
    $search_dirs += $dir
  }
}
& (Join-Path $ScriptDir "runtime_bundle.ps1") -DestDir $bin_dir -SearchDir $search_dirs
if ($LASTEXITCODE -ne 0) {
  Write-Error "Failed to bundle Windows runtime DLLs"
  exit 1
}
& (Join-Path $ScriptDir "verify_runtime.ps1") -BinDir $bin_dir
if ($LASTEXITCODE -ne 0) {
  Write-Error "Windows runtime DLL verification failed"
  exit 1
}

@{
  project = "InsightAT"
  cuda = $env:CUDA_PATH
  triplet = $triplet
  commit = $env:GITHUB_SHA
} | ConvertTo-Json | Set-Content (Join-Path $bin_dir "build-info.json")

@"
InsightAT Windows desktop package

GUI:    .\isat_sfm_gui.exe
Viewer: .\sfm-viewer-app\isat_sfm_viewer.exe
CLI:    .\bin\isat_sfm.exe

View Reconstruction in the GUI launches the bundled Viewer.
Add bin\ to PATH to run the command-line tools.
CUDA runtime DLLs are bundled in bin\. CUDA execution needs an NVIDIA driver and GPU.
"@ | Set-Content (Join-Path $package_root "README.txt") -Encoding ASCII

& (Join-Path $bin_dir "isat_project.exe") create -h
if ($LASTEXITCODE -ne 0) {
  Write-Error "isat_project.exe create -h smoke test failed"
  exit 1
}
if (-not (Test-Path (Join-Path $package_root "isat_sfm_gui.exe"))) {
  Write-Error "GUI executable missing from the Windows package"
  exit 1
}
if (-not (Test-Path (Join-Path $package_root "sfm-viewer-app\isat_sfm_viewer.exe"))) {
  Write-Error "Viewer executable missing from the Windows package"
  exit 1
}

if ($StageOnly) { return }

if (Test-Path $zip_path) { Remove-Item $zip_path -Force }
Compress-Archive -Path $package_root -DestinationPath $zip_path -CompressionLevel Optimal -Force
Write-Host "Windows package: $zip_path"
