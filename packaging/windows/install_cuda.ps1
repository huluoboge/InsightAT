# Install the CUDA 12.8 toolkit components needed to compile InsightAT on Windows.
# Skips Nsight, samples, documentation, and the display driver.
#
# Env:
#   INSIGHTAT_CUDA_VERSION  — toolkit version, default 12.8.1
#   CUDA_PATH               — used when nvcc.exe is already present

$ErrorActionPreference = "Stop"

$version = if ($env:INSIGHTAT_CUDA_VERSION) { $env:INSIGHTAT_CUDA_VERSION } else { "12.8.1" }
$short = "12.8"
$cudaRoot = "C:\Program Files\NVIDIA GPU Computing Toolkit\CUDA\v$short"
$nvcc = Join-Path $cudaRoot "bin\nvcc.exe"

function Find-VsInstall {
  $vswhere = Join-Path ${env:ProgramFiles(x86)} "Microsoft Visual Studio\Installer\vswhere.exe"
  if (-not (Test-Path $vswhere)) { return $null }
  $install = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
  if ($install) { return $install.Trim() }
  return $null
}

function Install-CudaVsIntegration([string]$ToolkitRoot) {
  $src = Join-Path $ToolkitRoot "extras\visual_studio_integration\MSBuildExtensions"
  if (-not (Test-Path $src)) {
    Write-Error "CUDA Visual Studio integration files were not found: $src"
    exit 1
  }
  $destinations = @()
  $vs = Find-VsInstall
  if ($vs) {
    $destinations += Join-Path $vs "MSBuild\Microsoft\VC\v170\BuildCustomizations"
  }
  $destinations += "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\MSBuild\Microsoft\VC\v170\BuildCustomizations"
  $copied = $false
  foreach ($dest in $destinations) {
    $parent = Split-Path -Parent $dest
    if (-not (Test-Path $parent)) { continue }
    New-Item -ItemType Directory -Force -Path $dest | Out-Null
    Copy-Item (Join-Path $src "*") $dest -Force
    Write-Host "Copied CUDA MSBuild integration to $dest"
    $copied = $true
  }
  if (-not $copied) {
    Write-Error "Could not install CUDA Visual Studio integration files."
    exit 1
  }
}

if (-not (Test-Path $nvcc)) {
  $installerName = "cuda_${version}_windows_network.exe"
  $url = "https://developer.download.nvidia.com/compute/cuda/$version/network_installers/$installerName"
  $installer = Join-Path $env:TEMP $installerName
  Write-Host "Downloading CUDA $version network installer"
  [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
  $attempt = 1
  while ($true) {
    try {
      Invoke-WebRequest -Uri $url -OutFile $installer -UseBasicParsing
      break
    } catch {
      if ($attempt -ge 3) { throw }
      Write-Warning "CUDA installer download failed (attempt $attempt): $($_.Exception.Message)"
      Start-Sleep -Seconds (5 * $attempt)
      $attempt += 1
    }
  }

  $packages = @(
    "nvcc_$short",
    "cudart_$short",
    "cublas_$short",
    "cublas_dev_$short",
    "cusolver_$short",
    "cusolver_dev_$short",
    "cusparse_$short",
    "cusparse_dev_$short",
    "nvjitlink_$short",
    "nvrtc_$short",
    "nvrtc_dev_$short",
    "nvfatbin_$short",
    "thrust_$short",
    "visual_studio_integration_$short"
  )
  Write-Host "Installing CUDA $version packages: $($packages -join ', ')"
  $proc = Start-Process -FilePath $installer -ArgumentList (@("-s") + $packages + @("-n")) -Wait -PassThru
  if ($proc.ExitCode -ne 0) {
    Write-Error "CUDA installer failed with exit code $($proc.ExitCode)"
    exit 1
  }
}

if (-not (Test-Path $nvcc)) {
  Write-Error "nvcc.exe was not found after CUDA installation: $nvcc"
  exit 1
}

Install-CudaVsIntegration $cudaRoot
& $nvcc --version
if ($LASTEXITCODE -ne 0) {
  Write-Error "nvcc --version failed"
  exit 1
}

Write-Host "CUDA_ROOT=$cudaRoot"
exit 0
