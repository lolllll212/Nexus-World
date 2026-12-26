#Requires -Version 5.1
<#
.SYNOPSIS
  Full Windows validation for nexus_world v3.3.1 on the local machine
  (target: Ryzen 5 7535HS). Builds with MSVC + viewer, runs the C
  determinism gate and differential ray fuzz, the Python smoke +
  bridge suites, records bench_throughput figures to
  windows_bench_log.txt, and soaks the read-only Win32 viewer against
  a live SHM publisher for $ViewerSoakSeconds without the Trunk
  stalling.

.EXAMPLE
  pwsh scripts\windows_validation.ps1            # 60 s viewer soak
  pwsh scripts\windows_validation.ps1 -ViewerSoakSeconds 120
#>
param(
    [int]$ViewerSoakSeconds = 60
)

$ErrorActionPreference = 'Continue'
$Results = [ordered]@{}
$RepoRoot = Split-Path -Parent $PSScriptRoot
Set-Location $RepoRoot

function Section([string]$Name) {
    Write-Host "`n=== $Name ===" -ForegroundColor Cyan
}
function Record([string]$Key, [bool]$Ok) {
    $Results[$Key] = $Ok
    Write-Host ("[{0}] {1}" -f ($(if ($Ok) { 'PASS' } else { 'FAIL' }), $Key)) `
        -ForegroundColor ($(if ($Ok) { 'Green' } else { 'Red' }))
}

# --- toolchain probes -------------------------------------------------
Section "Toolchain"
$cmake = Get-Command cmake -ErrorAction SilentlyContinue
$python = Get-Command python -ErrorAction SilentlyContinue
if (-not $python) { $python = Get-Command py -ErrorAction SilentlyContinue }
$cpu = (Get-CimInstance Win32_Processor | Select-Object -First 1).Name
Write-Host "CPU: $cpu"
Write-Host "cmake: $($cmake.Source)"
Write-Host "python: $($python.Source)"
Record "toolchain found" ([bool]$cmake -and [bool]$python)
if (-not $cmake) { exit 1 }

# --- 1. build (MSVC, viewer ON) ---------------------------------------
Section "Build (MSVC /O2 /arch:AVX2 /fp:precise /openmp, viewer ON)"
cmake -S . -B build -DNEXUS_VIEWER=ON -DNEXUS_BUILD_TESTS=ON
if ($LASTEXITCODE -ne 0) { Record "cmake configure" $false; exit 1 }
cmake --build build --config Release --parallel
Record "MSVC build (incl. nexus_viewer.exe)" ($LASTEXITCODE -eq 0)
if (-not $Results["MSVC build (incl. nexus_viewer.exe)"]) { exit 1 }

# --- 2. C tests --------------------------------------------------------
Section "C tests (ctest: determinism gate + ray fuzz)"
ctest --test-dir build -C Release --output-on-failure
Record "ctest determinism + ray_fuzz" ($LASTEXITCODE -eq 0)

# --- 3. M0 hash vs Linux pin -------------------------------------------
Section "M0 hash cross-platform comparison (Linux pin 7b3face2afbd32e1)"
$m0out = & .\build\Release\test_determinism.exe 2>&1 | Out-String
$m = [regex]::Match($m0out, 'M0HASH=([0-9a-f]{16})')
if ($m.Success) {
    Write-Host "Windows M0HASH = $($m.Groups[1].Value)"
    if ($m.Groups[1].Value -eq '7b3face2afbd32e1') {
        Record "M0 hash matches Linux (bit-identical determinism)" $true
    } else {
        Write-Host "MISMATCH vs Linux pin -- libm/FP divergence; internal determinism still gated by ctest above."
        Record "M0 hash matches Linux (bit-identical determinism)" $false
    }
} else {
    Record "M0 hash matches Linux (bit-identical determinism)" $false
}

# --- 4. Python suites ----------------------------------------------------
Section "Python smoke + bridge"
& $python.Source tests/test_python_smoke.py
Record "python smoke" ($LASTEXITCODE -eq 0)
& $python.Source tests/test_godot_bridge.py
Record "godot bridge" ($LASTEXITCODE -eq 0)

# --- 5. benchmark ---------------------------------------------------------
Section "bench_throughput (recorded to windows_bench_log.txt)"
$benchOut = & .\build\Release\bench_throughput.exe 2>&1 | Out-String
Write-Host $benchOut
$stamp = "--- {0} | {1} | {2} ---" -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'), $env:COMPUTERNAME, $cpu
Add-Content -Path windows_bench_log.txt -Value "`n$stamp`n$benchOut"
Record "bench_throughput ran + logged" ($LASTEXITCODE -eq 0)

# --- 6. viewer soak against live SHM publisher ----------------------------
Section "Viewer soak: read-only attach to live Win32 SHM for ${ViewerSoakSeconds}s"
$pubSeconds = $ViewerSoakSeconds + 20
$pubLog = Join-Path $env:TEMP "nexus_shm_publisher.log"
$pub = Start-Process -FilePath $python.Source `
    -ArgumentList "scripts\shm_publisher.py --seconds $pubSeconds" `
    -RedirectStandardOutput $pubLog -RedirectStandardError "$pubLog.err" -PassThru
Start-Sleep -Seconds 3   # let the publisher create + populate the segment
$viewer = Start-Process -FilePath .\build\Release\nexus_viewer.exe -PassThru
Start-Sleep -Seconds $ViewerSoakSeconds
$viewerAlive = -not $viewer.HasExited
Write-Host "viewer still running after ${ViewerSoakSeconds}s: $viewerAlive"
if ($viewerAlive) {
    $viewer.CloseMainWindow() | Out-Null
    Start-Sleep -Seconds 2
    if (-not $viewer.HasExited) { Stop-Process -Id $viewer.Id -Force }
}
$pub.WaitForExit(30000) | Out-Null
$pubLogText = ""
if (Test-Path $pubLog) { $pubLogText = Get-Content $pubLog -Raw }
Write-Host $pubLogText
$pubOk = $pubLogText -match 'PUBLISHER_DONE ticks=(\d+)'
$pubTicks = 0
if ($pubOk) { $pubTicks = [int]$Matches[1] }
Record "viewer attached 60s+ without crashing" $viewerAlive
# Trunk must have kept stepping while the viewer read (seqlock: reader
# never blocks writer). Require a healthy tick count in the window.
Record "SHM publisher kept ticking during soak (ticks=$pubTicks)" ($pubOk -and $pubTicks -gt 1000)

# --- summary ---------------------------------------------------------------
Section "Summary"
$failed = 0
foreach ($k in $Results.Keys) {
    Write-Host ("[{0}] {1}" -f ($(if ($Results[$k]) { 'PASS' } else { 'FAIL' }), $k))
    if (-not $Results[$k]) { $failed++ }
}
Write-Host "`n$failed failing section(s). Bench figures: windows_bench_log.txt"
exit $failed
