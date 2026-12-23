# Copy only the runtime DLLs required by the packaged Windows CLI binaries.
# Start from the executables, walk PE imports with dumpbin, and drop unused DLLs.
# nvcuda.dll stays with the NVIDIA display driver and is not bundled.
#
# Usage:
#   .\runtime_bundle.ps1 -DestDir <dir> [-SearchDir <dir> ...]

param(
  [Parameter(Mandatory = $true)]
  [string]$DestDir,
  [string[]]$SearchDir = @()
)

$ErrorActionPreference = "Stop"

function Get-DumpbinPath {
  $vswhere = Join-Path ${env:ProgramFiles(x86)} "Microsoft Visual Studio\Installer\vswhere.exe"
  if (-not (Test-Path $vswhere)) { return $null }
  $install = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
  if (-not $install) { return $null }
  $candidates = Get-ChildItem -Path (Join-Path $install.Trim() "VC\Tools\MSVC") -Filter dumpbin.exe -Recurse -ErrorAction SilentlyContinue |
    Where-Object { $_.FullName -match '\\Hostx64\\x64\\dumpbin\.exe$' } |
    Sort-Object FullName
  if ($candidates) { return $candidates[-1].FullName }
  return $null
}

function Test-SystemDll([string]$Name) {
  $lower = $Name.ToLowerInvariant()
  if ($lower -eq "nvcuda.dll" -or $lower -eq "nvml.dll") { return $true }
  if ($lower.StartsWith("api-ms-win-") -or $lower.StartsWith("ext-ms-")) { return $true }
  $system = @(
    "advapi32.dll", "bcrypt.dll", "cfgmgr32.dll", "combase.dll", "comdlg32.dll",
    "crypt32.dll", "dwmapi.dll", "gdi32.dll", "imm32.dll", "kernel32.dll",
    "kernelbase.dll", "msvcrt.dll", "ntdll.dll", "ole32.dll", "oleaut32.dll",
    "rpcrt4.dll", "sechost.dll", "setupapi.dll", "shell32.dll", "shlwapi.dll",
    "user32.dll", "userenv.dll", "uxtheme.dll", "version.dll", "winmm.dll",
    "ws2_32.dll", "wsock32.dll", "opengl32.dll", "glu32.dll", "normaliz.dll"
  )
  return $system -contains $lower
}

function Get-PeDependents([string]$Dumpbin, [string]$Binary) {
  $output = & $Dumpbin /DEPENDENTS $Binary 2>&1 | Out-String
  $names = @()
  foreach ($line in ($output -split "`r?`n")) {
    if ($line -match '^\s+([A-Za-z0-9._-]+\.dll)\s*$') {
      $names += $Matches[1]
    }
  }
  return $names
}

function Find-RuntimeDll([string]$Name, [string[]]$Roots) {
  foreach ($root in $Roots) {
    if (-not $root -or -not (Test-Path $root)) { continue }
    $direct = Join-Path $root $Name
    if (Test-Path $direct) { return (Resolve-Path $direct).Path }
  }

  # PopSift writes popsift.dll to build\third_party\popsift\Windows-AMD64\Release.
  # Walk nearby build roots so the green package still picks up project-built DLLs.
  foreach ($root in $Roots) {
    $dir = $root
    for ($i = 0; $i -lt 6 -and $dir; $i++) {
      foreach ($rel in @(
          "third_party\popsift\Windows-AMD64\Release\$Name",
          "third_party\popsift\Windows-AMD64\$Name",
          "build\third_party\popsift\Windows-AMD64\Release\$Name",
          "build\third_party\popsift\Windows-AMD64\$Name"
        )) {
        $candidate = Join-Path $dir $rel
        if (Test-Path $candidate) { return (Resolve-Path $candidate).Path }
      }
      $parent = Split-Path -Parent $dir
      if (-not $parent -or $parent -eq $dir) { break }
      $dir = $parent
    }
  }

  $system32 = Join-Path $env:SystemRoot "System32\$Name"
  if (Test-Path $system32) { return $system32 }
  return $null
}

if (-not (Test-Path $DestDir)) {
  New-Item -ItemType Directory -Force -Path $DestDir | Out-Null
}

$roots = @($DestDir) + $SearchDir
if ($env:CUDA_PATH) {
  $roots += (Join-Path $env:CUDA_PATH "bin")
  $roots += (Join-Path $env:CUDA_PATH "bin\x64")
}
$triplet = if ($env:VCPKG_DEFAULT_TRIPLET) { $env:VCPKG_DEFAULT_TRIPLET } else { "x64-windows-release" }
if ($env:VCPKG_INSTALLED_DIR) {
  $roots += (Join-Path $env:VCPKG_INSTALLED_DIR "$triplet\bin")
}
if ($env:VCPKG_ROOT) {
  $roots += (Join-Path $env:VCPKG_ROOT "installed\$triplet\bin")
}

$dumpbin = Get-DumpbinPath
if (-not $dumpbin) {
  Write-Error "dumpbin.exe was not found; cannot determine required runtime DLLs."
  exit 1
}

$pending = New-Object System.Collections.Generic.Queue[string]
Get-ChildItem -Path $DestDir -File -Filter "*.exe" | ForEach-Object {
  $pending.Enqueue($_.FullName)
}
if ($pending.Count -eq 0) {
  Write-Error "No executables found in $DestDir; cannot determine required runtime DLLs."
  exit 1
}

$seen = @{}
$needed = @{}
$copied = 0
$missing = @()
while ($pending.Count -gt 0) {
  $binary = $pending.Dequeue()
  $key = $binary.ToLowerInvariant()
  if ($seen.ContainsKey($key)) { continue }
  $seen[$key] = $true

  foreach ($dep in (Get-PeDependents $dumpbin $binary)) {
    if (Test-SystemDll $dep) { continue }
    $needed[$dep.ToLowerInvariant()] = $dep
    $dest = Join-Path $DestDir $dep
    if (-not (Test-Path $dest)) {
      $src = Find-RuntimeDll $dep $roots
      if (-not $src) {
        $missing += "$(Split-Path -Leaf $binary) -> $dep"
        continue
      }
      Copy-Item $src $dest -Force
      $copied += 1
    }
    if (Test-Path $dest) { $pending.Enqueue($dest) }
  }
}

if ($missing.Count -gt 0) {
  Write-Error ("Required runtime DLLs were not found:`n  " + ($missing -join "`n  "))
  exit 1
}

$removed = 0
Get-ChildItem -Path $DestDir -File -Filter "*.dll" | ForEach-Object {
  if (-not $needed.ContainsKey($_.Name.ToLowerInvariant())) {
    Remove-Item $_.FullName -Force
    $removed += 1
  }
}

Write-Host "Required runtime DLLs in ${DestDir}:"
$total = 0
Get-ChildItem -Path $DestDir -File -Filter "*.dll" | Sort-Object Length -Descending | ForEach-Object {
  $total += $_.Length
  "{0,12:N0}  {1}" -f $_.Length, $_.Name | Write-Host
}
Write-Host ("Bundled {0} required DLLs ({1:N1} MB); copied {2}, removed {3} unused." -f `
  $needed.Count, ($total / 1MB), $copied, $removed)
exit 0
