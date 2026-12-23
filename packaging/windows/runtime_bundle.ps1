# Copy vcpkg, CUDA, and recursive PE runtime DLLs next to Windows CLI binaries.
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

if ($env:CUDA_PATH -and (Test-Path (Join-Path $env:CUDA_PATH "bin"))) {
  $cudaBin = Join-Path $env:CUDA_PATH "bin"
  $patterns = @(
    "cudart64_*.dll",
    "cublas64_*.dll",
    "cublasLt64_*.dll",
    "cusolver64_*.dll",
    "cusparse64_*.dll",
    "nvJitLink*.dll",
    "nvrtc64_*.dll",
    "nvrtc-builtins64_*.dll",
    "cufft64_*.dll"
  )
  foreach ($pattern in $patterns) {
    Get-ChildItem -Path $cudaBin -Filter $pattern -File -ErrorAction SilentlyContinue | ForEach-Object {
      Copy-Item $_.FullName (Join-Path $DestDir $_.Name) -Force
    }
  }
}

$dumpbin = Get-DumpbinPath
if (-not $dumpbin) {
  Write-Warning "dumpbin.exe was not found; copied CUDA redistributable DLLs without a recursive dependency walk."
  exit 0
}

$pending = New-Object System.Collections.Generic.Queue[string]
Get-ChildItem -Path $DestDir -File | Where-Object { $_.Extension -match '\.(exe|dll)$' } | ForEach-Object {
  $pending.Enqueue($_.FullName)
}

$seen = @{}
$copied = 0
while ($pending.Count -gt 0) {
  $binary = $pending.Dequeue()
  $key = $binary.ToLowerInvariant()
  if ($seen.ContainsKey($key)) { continue }
  $seen[$key] = $true

  foreach ($dep in (Get-PeDependents $dumpbin $binary)) {
    if (Test-SystemDll $dep) { continue }
    $dest = Join-Path $DestDir $dep
    if (-not (Test-Path $dest)) {
      $src = Find-RuntimeDll $dep $roots
      if (-not $src) {
        Write-Warning "Runtime DLL not found for $(Split-Path -Leaf $binary): $dep"
        continue
      }
      Copy-Item $src $dest -Force
      $copied += 1
    }
    if (Test-Path $dest) { $pending.Enqueue($dest) }
  }
}

Write-Host "Bundled runtime DLLs into $DestDir (copied $copied additional files)"
exit 0
