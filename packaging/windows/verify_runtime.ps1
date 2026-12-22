# Verify packaged Windows CLI binaries can resolve non-system DLLs from bin\.
# nvcuda.dll is provided by the NVIDIA display driver and is allowed to be absent.

param(
  [Parameter(Mandatory = $true)]
  [string]$BinDir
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
    "ws2_32.dll", "wsock32.dll", "opengl32.dll", "glu32.dll"
  )
  return $system -contains $lower
}

if (-not (Test-Path $BinDir)) {
  Write-Error "Package bin directory not found: $BinDir"
  exit 1
}

$cudaBuild = $env:CUDA_PATH -and (Test-Path (Join-Path $env:CUDA_PATH "bin\nvcc.exe"))
if ($cudaBuild) {
  $cudart = Get-ChildItem -Path $BinDir -Filter "cudart64_*.dll" -File -ErrorAction SilentlyContinue
  $cublas = Get-ChildItem -Path $BinDir -Filter "cublas64_*.dll" -File -ErrorAction SilentlyContinue
  $cusolver = Get-ChildItem -Path $BinDir -Filter "cusolver64_*.dll" -File -ErrorAction SilentlyContinue
  if (-not $cudart -or -not $cublas -or -not $cusolver) {
    Write-Error "CUDA package is missing cudart/cublas/cusolver DLLs in $BinDir"
    exit 1
  }
}

$dumpbin = Get-DumpbinPath
if (-not $dumpbin) {
  Write-Error "dumpbin.exe was not found; cannot verify packaged DLL dependencies."
  exit 1
}

$missing = @()
$pending = New-Object System.Collections.Generic.Queue[string]
Get-ChildItem -Path $BinDir -File | Where-Object { $_.Extension -match '\.(exe|dll)$' } | ForEach-Object {
  $pending.Enqueue($_.FullName)
}
$seen = @{}
while ($pending.Count -gt 0) {
  $binary = $pending.Dequeue()
  $key = $binary.ToLowerInvariant()
  if ($seen.ContainsKey($key)) { continue }
  $seen[$key] = $true
  $output = & $dumpbin /DEPENDENTS $binary 2>&1 | Out-String
  foreach ($line in ($output -split "`r?`n")) {
    if ($line -notmatch '^\s+([A-Za-z0-9._-]+\.dll)\s*$') { continue }
    $dep = $Matches[1]
    if (Test-SystemDll $dep) { continue }
    $depPath = Join-Path $BinDir $dep
    if (-not (Test-Path $depPath)) {
      $missing += "$(Split-Path -Leaf $binary) -> $dep"
    } else {
      $pending.Enqueue($depPath)
    }
  }
}

if ($missing.Count -gt 0) {
  Write-Error ("Packaged CLI is missing runtime DLLs:`n  " + ($missing -join "`n  "))
  exit 1
}

Write-Host "Windows runtime DLL check OK: $BinDir"
exit 0
