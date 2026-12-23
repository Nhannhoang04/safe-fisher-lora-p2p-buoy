[CmdletBinding()]
param()

$ErrorActionPreference = "Stop"
$verifyDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$tempBase = [System.IO.Path]::GetFullPath([System.IO.Path]::GetTempPath())
$buildDir = Join-Path $tempBase ("safe-fisher-" + [guid]::NewGuid().ToString("N"))

function Resolve-Tool {
  param([string[]]$Names)
  foreach ($name in $Names) {
    $command = Get-Command $name -ErrorAction SilentlyContinue
    if ($command) {
      return $command.Source
    }
  }
  throw "Missing required tool. Install one of: $($Names -join ', ')"
}

function Resolve-OptionalTool {
  param([string[]]$Names)
  foreach ($name in $Names) {
    $command = Get-Command $name -ErrorAction SilentlyContinue
    if ($command) {
      return $command.Source
    }
  }
  return $null
}

function Enter-MsvcEnvironment {
  $vswhere = Join-Path ${env:ProgramFiles(x86)} "Microsoft Visual Studio\Installer\vswhere.exe"
  if (-not (Test-Path -LiteralPath $vswhere)) { return $false }
  $install = & $vswhere -latest -products * `
    -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 `
    -property installationPath
  if (-not $install) { return $false }
  $launcher = Join-Path $install "Common7\Tools\Launch-VsDevShell.ps1"
  if (-not (Test-Path -LiteralPath $launcher)) { return $false }
  . $launcher -Arch amd64 -HostArch amd64 -SkipAutomaticLocation
  return $true
}

Push-Location $verifyDir
try {
  $python = if ($env:PYTHON) { $env:PYTHON } else { Resolve-Tool @("python3", "python", "py") }
  $compiler = if ($env:CXX) { $env:CXX } else { Resolve-OptionalTool @("g++") }
  $compilerKind = "gnu"
  if (-not $compiler) {
    if (-not (Enter-MsvcEnvironment)) {
      throw "Missing required C++ toolchain. Install g++ or Visual Studio C++ tools."
    }
    $compiler = Resolve-Tool @("cl")
    $compilerKind = "msvc"
  } elseif ([System.IO.Path]::GetFileNameWithoutExtension($compiler) -eq "cl") {
    $compilerKind = "msvc"
  }

  if ([System.IO.Path]::GetFileNameWithoutExtension($python) -eq "py") {
    & $python -3 build_sketch_checks.py
  } else {
    & $python build_sketch_checks.py
  }
  if ($LASTEXITCODE -ne 0) { throw "Sketch consistency check failed" }

  New-Item -ItemType Directory -Path $buildDir | Out-Null
  $flags = if ($compilerKind -eq "msvc") {
    @("/nologo", "/std:c++14", "/W4", "/WX", "/O2", "/EHsc")
  } else {
    @("-std=c++11", "-Wall", "-Wextra", "-Werror", "-O2")
  }
  $targets = @(
    @("adaptive_observer_test.cpp", "adaptive_observer_test.exe"),
    @("adaptive_control_test.cpp", "adaptive_control_test.exe"),
    @("adaptive_failover_test.cpp", "adaptive_failover_test.exe"),
    @("sos_button_test.cpp", "sos_button_test.exe"),
    @("dashboard_test.cpp", "dashboard_test.exe"),
    @("tests.cpp", "tests.exe"),
    @("integration.cpp", "integration.exe"),
    @("regression.cpp", "regression.exe"),
    @("kpi_sos_state_test.cpp", "kpi_sos_state_test.exe"),
    @("relay_sos_observer_test.cpp", "relay_sos_observer_test.exe"),
    @("relay_dispatch_test.cpp", "relay_dispatch_test.exe")
  )

  foreach ($target in $targets) {
    $output = Join-Path $buildDir $target[1]
    if ($compilerKind -eq "msvc") {
      $object = Join-Path $buildDir ([System.IO.Path]::GetFileNameWithoutExtension($target[0]) + ".obj")
      & $compiler @flags $target[0] "/Fo:$object" "/Fe:$output"
    } else {
      & $compiler @flags $target[0] -o $output
    }
    if ($LASTEXITCODE -ne 0) { throw "Compilation failed: $($target[0])" }
    # PowerShell 5.1 turns native stderr into a terminating error even when
    # merged; redirect to files so benign test diagnostics do not abort the suite.
    $stdoutPath = Join-Path $buildDir ($target[1] + ".stdout.txt")
    $stderrPath = Join-Path $buildDir ($target[1] + ".stderr.txt")
    $process = Start-Process -FilePath $output -NoNewWindow -Wait -PassThru `
      -RedirectStandardOutput $stdoutPath -RedirectStandardError $stderrPath
    if (Test-Path -LiteralPath $stdoutPath) {
      Get-Content -LiteralPath $stdoutPath | Write-Output
    }
    if (Test-Path -LiteralPath $stderrPath) {
      Get-Content -LiteralPath $stderrPath | Write-Output
    }
    if ($process.ExitCode -ne 0) { throw "Test failed: $($target[0])" }
  }
  $parity = @()
  foreach ($enabled in @(0, 1)) {
    $traceExe = Join-Path $buildDir ("relay_trace_" + $enabled + ".exe")
    if ($compilerKind -eq "msvc") {
      & $compiler @flags ("/DSAFE_FISHER_RELAY_SOS_OBSERVER=" + $enabled) relay_protocol_trace.cpp ("/Fo:" + (Join-Path $buildDir ("trace_" + $enabled + ".obj"))) "/Fe:$traceExe"
    } else {
      & $compiler @flags ("-DSAFE_FISHER_RELAY_SOS_OBSERVER=" + $enabled) relay_protocol_trace.cpp -o $traceExe
    }
    if ($LASTEXITCODE -ne 0) { throw 'Trace compilation failed' }
    foreach ($blocked in @(0, 1)) {
      $traceFile = Join-Path $buildDir ("trace_" + $enabled + "_" + $blocked + ".txt")
      & $traceExe $blocked | Set-Content -LiteralPath $traceFile -Encoding utf8
      if ($LASTEXITCODE -ne 0) { throw 'Trace execution failed' }
    }
  }
  foreach ($blocked in @(0, 1)) {
    $reference = Join-Path $buildDir ("trace_0_" + $blocked + ".txt")
    $candidate = Join-Path $buildDir ("trace_1_" + $blocked + ".txt")
    $hash = (Get-FileHash -LiteralPath $reference -Algorithm SHA256).Hash
    if ($hash -ne (Get-FileHash -LiteralPath $candidate -Algorithm SHA256).Hash) { throw 'Radio trace differs with observer ON/OFF' }
    $parity += @{usb_blocked=[bool]$blocked;sha256=$hash;trace_lines=@(Get-Content -LiteralPath $candidate).Count;equal=$true}
  }
  $parity | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $verifyDir '..\TRACE_PARITY.json') -Encoding utf8
  Write-Output 'Observer ON/OFF radio bytes + simulated launch times: identical, USB normal/blocked (HOST ONLY)'

} finally {
  Pop-Location
  $resolvedBuild = [System.IO.Path]::GetFullPath($buildDir)
  if (Test-Path -LiteralPath $resolvedBuild) {
    if (-not $resolvedBuild.StartsWith($tempBase, [System.StringComparison]::OrdinalIgnoreCase)) {
      throw "Refusing to remove a build directory outside the temp root"
    }
    Remove-Item -Recurse -Force -LiteralPath $resolvedBuild
  }
}
