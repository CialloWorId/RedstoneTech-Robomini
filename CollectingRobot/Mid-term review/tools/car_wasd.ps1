param(
    [double]$start = 0.4,    # initial speed magnitude 0.1 ~ 1.0
    [double]$step = 0.1,     # Up/Down arrow speed step
    [switch]$oldwiring       # add this if motor plugs are NOT swapped yet (vy and w signs reversed)
)
# WASD drive for task4_c8t6 (mc protocol, 115200, CH340).
# Hold W/S = forward/back, A/D = strafe left/right, Q/E = rotate CCW/CW.
# Hold Space = brake. Up/Down arrow = speed +/- step. Esc = quit.
# Sends one mcC frame every 100ms (firmware stops after 500ms of silence).
# NOTE: global key state -> do not type WASD in other windows while driving.
# Close the serial assistant first (COM port must be free).
# Usage: powershell -ExecutionPolicy Bypass -File E:\1\car_wasd.ps1 -start 0.4
#        (no plug swap yet: add -oldwiring)
$ErrorActionPreference = 'Stop'
$dev = Get-CimInstance Win32_PnPEntity | Where-Object { $_.Name -match 'CH340.*\(COM(\d+)\)' } | Select-Object -First 1
if (-not $dev) { Write-Output 'no CH340 found'; exit 1 }
$null = $dev.Name -match 'COM(\d+)'
$port = 'COM' + $Matches[1]

Add-Type @"
using System;
using System.Runtime.InteropServices;
public static class KeyState {
    [DllImport("user32.dll")] public static extern short GetAsyncKeyState(int vKey);
    public static bool Down(int vk) { return (GetAsyncKeyState(vk) & 0x8000) != 0; }
}
"@

$sp = New-Object System.IO.Ports.SerialPort($port, 115200, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$sp.NewLine = "`n"
$sp.ReadTimeout = 20
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.Open()

# opening the port may reset the MCU: wait for boot
Start-Sleep -Milliseconds 1500

$spd = [double]$start
if ($spd -lt 0.1) { $spd = 0.1 }
if ($spd -gt 1.0) { $spd = 1.0 }
$k = 1.0
if ($oldwiring) { $k = -1.0 }

$sw = [System.Diagnostics.Stopwatch]::StartNew()
$nextSend = 0.0
$lastLine = ''

Write-Output '---- car_wasd ----'
Write-Output "port=$port speed=$spd oldwiring=$($oldwiring.IsPresent)"
Write-Output 'Hold W/S=fwd/back  A/D=strafe  Q/E=rotate  Space=brake  Up/Down=speed  Esc=quit'

while ($true) {
    $t = $sw.Elapsed.TotalSeconds

    # VK codes: W=0x57 A=0x41 S=0x53 D=0x44 Q=0x51 E=0x45 Space=0x20
    #           Up=0x26 Down=0x28 Esc=0x1B
    if ([KeyState]::Down(0x1B)) { break }

    if ([KeyState]::Down(0x26)) {       # Up: faster
        $spd += $step
        if ($spd -gt 1.0) { $spd = 1.0 }
        Start-Sleep -Milliseconds 120
    }
    if ([KeyState]::Down(0x28)) {       # Down: slower
        $spd -= $step
        if ($spd -lt 0.1) { $spd = 0.1 }
        Start-Sleep -Milliseconds 120
    }

    $nx = 0.0; $ny = 0.0; $nw = 0.0
    if ([KeyState]::Down(0x57)) { $nx += 1.0 }   # W
    if ([KeyState]::Down(0x53)) { $nx -= 1.0 }   # S
    if ([KeyState]::Down(0x41)) { $ny += 1.0 }   # A = left
    if ([KeyState]::Down(0x44)) { $ny -= 1.0 }   # D = right
    if ([KeyState]::Down(0x51)) { $nw += 1.0 }   # Q = CCW
    if ([KeyState]::Down(0x45)) { $nw -= 1.0 }   # E = CW
    if ([KeyState]::Down(0x20)) { $nx = 0.0; $ny = 0.0; $nw = 0.0 }   # Space = brake

    $vx = $nx * $spd
    $vy = $ny * $spd * $k
    $w  = $nw * $spd * $k

    if ($t -ge $nextSend) {
        $nextSend = $t + 0.1
        $cmd = ('mcC,{0:F2},{1:F2},{2:F2},90' -f $vx, $vy, $w)
        try { $sp.WriteLine($cmd) } catch { Write-Output 'serial write failed, exit'; break }
    }
    # print only when the command state changes (quiet while idle)
    $line = ("vx={0:F2} vy={1:F2} w={2:F2} spd={3:F2}" -f $vx, $vy, $w, $spd)
    if ($line -ne $lastLine) {
        $lastLine = $line
        Write-Output ("  " + $line)
    }
    try { $null = $sp.ReadExisting() } catch { }
    Start-Sleep -Milliseconds 5
}

$sp.WriteLine('mcC,0,0,0,90')
Start-Sleep -Milliseconds 150
$sp.WriteLine('mcC,0,0,0,90')
Start-Sleep -Milliseconds 150
$sp.Close()
Write-Output 'stopped, closed'
