# Bench self-test runner for the ESP32-S3 (see SOFTWARE.md, "Hardware self-tests").
#
# Builds one example from firmware/examples/, flashes it over the CP210x
# bridge, resets the board through RTS, captures the serial log and prints a
# verdict: PASS only if the log has "TEST <name> DONE", at least one
# "TEST <name> PASS" line and no "TEST <name> FAIL" or "TEST <name> SKIP"
# line (a skipped check was not verified, so it cannot count as PASS).
# Exit code: 0 only if every requested test PASSes (and, for -All/-Main,
# the main firmware is confirmed back); 1 on FAIL, SKIP or NOT_RUN; 2 on
# usage errors.
#
#   .\hwtest.ps1 -Name hw_watchdog            # one test, default capture time
#   .\hwtest.ps1 -All                         # every test, then the main firmware
#   .\hwtest.ps1 -Main                        # flash the main firmware back
#
# Needs: espup environment (~/export-esp.ps1), espflash, the board on -Port.
# Only one program may use the serial port at a time.
param(
    [string]$Name,
    [switch]$All,
    [switch]$Main,
    [string]$Port = 'COM4',
    [int]$Seconds = 0
)
$ErrorActionPreference = 'Continue'
. "$HOME\export-esp.ps1"
Set-Location $PSScriptRoot
$logDir = Join-Path $PSScriptRoot 'target\hwtests'
New-Item -ItemType Directory -Force $logDir | Out-Null

# Capture time per test (seconds): covers boot, any deliberate reset and the
# test itself (hw_inputs has a 10 s press window).
$Capture = [ordered]@{
    hw_watchdog   = 8
    hw_panic      = 8
    hw_pwm        = 6
    hw_inputs     = 14
    hw_adc_timing = 10
    hw_ultrasonic = 16
}

function Invoke-FlashAndCapture([string]$elf, [int]$secs) {
    $ok = $false
    for ($i = 0; $i -lt 5; $i++) {
        espflash flash --port $Port --non-interactive $elf 2>&1 | Select-Object -Last 2 | ForEach-Object { "$_" }
        if ($LASTEXITCODE -eq 0) { $ok = $true; break }
        "flash attempt $i failed (port busy?), retrying in 10 s"
        Start-Sleep -Seconds 10
    }
    if (-not $ok) { return $null }
    $p = New-Object System.IO.Ports.SerialPort $Port, 115200, 'None', 8, 'One'
    $p.DtrEnable = $false
    $p.RtsEnable = $false
    $p.Open()
    $p.DiscardInBuffer()
    # RTS pulse = EN reset on the CP210x DevKit wiring.
    $p.RtsEnable = $true; Start-Sleep -Milliseconds 100; $p.RtsEnable = $false
    $sb = New-Object System.Text.StringBuilder
    $end = (Get-Date).AddSeconds($secs + 2)
    while ((Get-Date) -lt $end) { [void]$sb.Append($p.ReadExisting()); Start-Sleep -Milliseconds 100 }
    [void]$sb.Append($p.ReadExisting())
    $p.Close()
    return $sb.ToString()
}

# Number of requested checks that did not PASS; drives the exit code.
# Kept in script scope because function output is the printed log lines.
$script:NotPassed = 0

function Invoke-Test([string]$test) {
    $secs = if ($Seconds -gt 0) { $Seconds } elseif ($Capture.Contains($test)) { $Capture[$test] } else { 10 }
    cargo build --release --locked --example $test 2>&1 | Select-Object -Last 1 | ForEach-Object { "$_" }
    if ($LASTEXITCODE -ne 0) { "RESULT $test NOT_RUN (build failed)"; $script:NotPassed++; return }
    $log = Invoke-FlashAndCapture "target\xtensa-esp32s3-none-elf\release\examples\$test" $secs
    if ($null -eq $log) { "RESULT $test NOT_RUN (flash failed)"; $script:NotPassed++; return }
    [System.IO.File]::WriteAllText((Join-Path $logDir "$test.log"), $log)
    $lines = $log -split "`n" | Where-Object { $_ -match "^TEST $test " }
    $lines
    $pass = ($lines | Where-Object { $_ -match "^TEST $test PASS" }).Count -gt 0
    $fail = ($lines | Where-Object { $_ -match "^TEST $test FAIL" }).Count -gt 0
    $skip = ($lines | Where-Object { $_ -match "^TEST $test SKIP" }).Count -gt 0
    $done = ($lines | Where-Object { $_ -match "^TEST $test DONE" }).Count -gt 0
    $verdict = if ($done -and $pass -and -not $fail -and -not $skip) { 'PASS' } elseif ($done -and -not $fail) { 'SKIP' } else { 'FAIL' }
    if ($verdict -ne 'PASS') { $script:NotPassed++ }
    "RESULT $test $verdict (log: $logDir\$test.log)"
}

function Restore-Main {
    cargo build --release --locked 2>&1 | Select-Object -Last 1 | ForEach-Object { "$_" }
    $log = Invoke-FlashAndCapture 'target\xtensa-esp32s3-none-elf\release\circuit-race-firmware' 4
    if ($log -match 'booted: IDLE, duty 0') { 'RESULT main firmware restored (booted: IDLE, duty 0)' }
    else { 'RESULT main firmware NOT confirmed: check the serial log'; $script:NotPassed++ }
}

if ($All) {
    foreach ($t in $Capture.Keys) { Invoke-Test $t }
    Restore-Main
} elseif ($Name) {
    Invoke-Test $Name
} elseif ($Main) {
    Restore-Main
} else {
    'Usage: .\hwtest.ps1 -Name <example> | -All | -Main  [-Port COM4] [-Seconds N]'
    exit 2
}
if ($script:NotPassed -gt 0) { exit 1 }
exit 0
