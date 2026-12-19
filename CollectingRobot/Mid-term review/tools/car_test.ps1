param(
    [string]$cmd = 'mcC,0.3,0,0,90',
    [double]$sec = 3.0,
    [string]$seq = '',
    [string]$port = '',
    [switch]$dry
)
# Task 4 serial test: C8T6 + Songjia 4-ch encoder motor module (115200 8N1).
# Sends one mcC frame every 100ms for $sec seconds (the board stops itself after 500ms of silence),
# prints SPD/other lines, and ALWAYS tries to send a stop frame at the end.
# ASCII-only on purpose: Windows PowerShell 5.1 misreads UTF-8-without-BOM scripts.
#
# Usage (close the serial assistant first - only one program can open the COM port):
#   powershell -ExecutionPolicy Bypass -File E:\1\car_test.ps1 -cmd 'mcC,0.5,0,0,90' -sec 3
#   powershell -ExecutionPolicy Bypass -File E:\1\car_test.ps1 -seq '0.2:2,0.5:2,1.0:2,0:1'
#       -> mcC,0.2,0,0,90 for 2s, then 0.5 for 2s, 1.0 for 2s, 0 for 1s, then stop
#   add -port COM7 if several CH340 devices are plugged in
#   add -dry to only print the send plan (no serial port is opened)

# ---------- 1. build the send plan ----------
$plan = @()
if ($seq -ne '') {
    foreach ($tok in ($seq -split '[,;]')) {
        $t = $tok.Trim()
        if ($t -eq '') { continue }
        $kv = $t -split ':'
        if ($kv.Count -ne 2) { Write-Output ("bad -seq item: " + $t); exit 1 }
        [double]$d = 0.0
        if (-not [double]::TryParse($kv[1].Trim(), [ref]$d) -or $d -le 0) {
            Write-Output ("bad duration in -seq item: " + $t); exit 1
        }
        $plan += [pscustomobject]@{ cmd = ('mcC,' + $kv[0].Trim() + ',0,0,90'); sec = $d }
    }
    if ($plan.Count -eq 0) { Write-Output 'empty -seq'; exit 1 }
} else {
    if ($sec -le 0) { Write-Output 'sec must be > 0'; exit 1 }
    $plan += [pscustomobject]@{ cmd = $cmd; sec = $sec }
}

if ($dry) {
    foreach ($st in $plan) { Write-Output ("plan: " + $st.cmd + "  for " + $st.sec + " s") }
    Write-Output 'plan: mcC,0,0,0,90 (final stop)'
    Write-Output 'dry run, nothing sent'
    exit 0
}

# ---------- 2. find the CH340 COM port ----------
if ($port -ne '') {
    $port = $port.ToUpper()
} else {
    $devs = @(Get-CimInstance Win32_PnPEntity | Where-Object { $_.Name -match 'CH340.*\(COM(\d+)\)' })
    if ($devs.Count -eq 0) { Write-Output 'no CH340 found'; exit 1 }
    if ($devs.Count -gt 1) {
        Write-Output 'multiple CH340 ports found - add -port COMx:'
        foreach ($d in $devs) { Write-Output ("  " + $d.Name) }
        exit 1
    }
    $null = $devs[0].Name -match '(COM\d+)'
    $port = $Matches[1]
}
Write-Output ("port=" + $port + " steps=" + $plan.Count)

# ---------- 3. open, wait for boot after DTR reset, send ----------
$sp = New-Object System.IO.Ports.SerialPort($port, 115200, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$sp.NewLine = "`n"
$sp.ReadTimeout = 50
$sp.DtrEnable = $false
$sp.RtsEnable = $false
try {
    $sp.Open()
} catch {
    Write-Output ("open failed: " + $_.Exception.Message)
    Write-Output 'close the serial assistant (or check the COM number), then retry'
    exit 1
}

# opening this CH340 resets the C8T6: wait 1.5s and drain the boot banner
$bootEnd = (Get-Date).AddMilliseconds(1500)
while ((Get-Date) -lt $bootEnd) {
    try { $l = $sp.ReadLine().Trim(); if ($l) { Write-Output ("boot: " + $l) } } catch { }
}

$fault = $false
try {
    foreach ($st in $plan) {
        Write-Output ("send: " + $st.cmd + "  for " + $st.sec + " s")
        $end = (Get-Date).AddSeconds($st.sec)
        $next = Get-Date
        while ((Get-Date) -lt $end) {
            if ((Get-Date) -ge $next) {
                $sp.WriteLine($st.cmd)
                $next = (Get-Date).AddMilliseconds(100)
            }
            try {
                $l = $sp.ReadLine().Trim()
                if ($l -and $l -ne 'OK') { Write-Output ("rx: " + $l) }
            } catch { }
        }
    }
} catch {
    $fault = $true
    Write-Output ("serial error: " + $_.Exception.Message)
} finally {
    # stop first, even if a write failed above; the firmware watchdog (500ms) is the last line of defence
    try { $sp.WriteLine('mcC,0,0,0,90'); Start-Sleep -Milliseconds 250 } catch { Write-Output 'stop frame not sent (firmware timeout stops the wheels)' }
    try { if ($sp.IsOpen) { $sp.Close() } } catch { }
}
if ($fault) { Write-Output 'ended with serial error'; exit 1 }
Write-Output 'stop sent, closed'
