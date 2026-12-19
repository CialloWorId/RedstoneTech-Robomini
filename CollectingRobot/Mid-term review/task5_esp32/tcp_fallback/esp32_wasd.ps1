param(
    [string]$ip = '192.168.137.117',
    [double]$start = 0.4,    # initial speed magnitude 0.1 ~ 1.0
    [double]$step = 0.1,     # Up/Down arrow speed step
    [switch]$oldwiring       # add this if motor plugs are NOT swapped yet (vy and w signs reversed)
)
# WASD remote over WiFi TCP for esp32_ctrl.ino (mc frame + CRC16/MODBUS).
# Hold W/S = forward/back, A/D = strafe left/right, Q/E = rotate CCW/CW.
# Hold Space = brake. Up/Down arrow = speed +/- step. Esc = quit.
# Sends velocity cmd 0x01 every 100ms and status poll 0x04 every 250ms.
# NOTE: global key state -> do not type WASD in other windows while driving.
# Usage: powershell -ExecutionPolicy Bypass -File E:\1\esp32_wasd.ps1 -ip 192.168.137.117 -start 0.4
#        (no plug swap yet: add -oldwiring)
$ErrorActionPreference = 'Stop'

Add-Type @"
using System;
using System.Runtime.InteropServices;
public static class KeyState {
    [DllImport("user32.dll")] public static extern short GetAsyncKeyState(int vKey);
    public static bool Down(int vk) { return (GetAsyncKeyState(vk) & 0x8000) != 0; }
}
"@

function Get-Crc16([byte[]]$data) {
    $crc = 0xFFFF
    foreach ($b in $data) {
        $crc = $crc -bxor $b
        for ($i = 0; $i -lt 8; $i++) {
            if ($crc -band 1) { $crc = ($crc -shr 1) -bxor 0xA001 } else { $crc = $crc -shr 1 }
        }
    }
    return $crc
}

function Build-Frame([byte[]]$payload) {
    $n = $payload.Length
    $buf = New-Object byte[] (3 + $n + 2)
    $buf[0] = 0x6D
    $buf[1] = 0x63
    $buf[2] = [byte]$n
    if ($n -gt 0) { [Array]::Copy($payload, 0, $buf, 3, $n) }
    $crc = Get-Crc16 ($buf[0..(2 + $n)])
    $buf[3 + $n] = [byte]($crc -band 0xFF)
    $buf[4 + $n] = [byte](($crc -shr 8) -band 0xFF)
    return ,$buf
}

function To-S8([double]$v) {
    $i = [int][Math]::Round($v * 100)
    if ($i -gt 127) { $i = 127 }
    if ($i -lt -128) { $i = -128 }
    if ($i -lt 0) { $i = 256 + $i }
    return [byte]$i
}

$tcp = New-Object System.Net.Sockets.TcpClient
$tcp.NoDelay = $true
try { $tcp.Connect($ip, 8080) } catch { Write-Output ("connect failed: " + $_.Exception.Message); exit 1 }
$stream = $tcp.GetStream()
$stream.ReadTimeout = 50

$rx = New-Object System.Collections.Generic.List[byte]
$script:lastSpd = ''

function Handle-Payload([byte[]]$p) {
    if ($p.Length -eq 11 -and $p[0] -eq 0x84) {
        $online = $p[1]; $lock = $p[2]
        $s = @()
        for ($i = 0; $i -lt 4; $i++) {
            $v = [int]$p[3 + 2 * $i] -bor ([int]$p[4 + 2 * $i] -shl 8)
            if ($v -ge 32768) { $v -= 65536 }
            $s += $v
        }
        $tail = '--'
        if ($online -ne 0) { $tail = 'OK' }
        if ($lock -ne 0) { $tail = $tail + ' LOCK' }
        $line = ("SPD {0} {1} {2} {3} mm/s {4}" -f $s[0], $s[1], $s[2], $s[3], $tail)
        if ($line -ne $script:lastSpd) {
            $script:lastSpd = $line
            Write-Output ("  " + $line)
        }
    }
}

function Poll-Frames {
    $tmp = New-Object byte[] 256
    while ($stream.DataAvailable) {
        $n = $stream.Read($tmp, 0, $tmp.Length)
        if ($n -le 0) { break }
        for ($i = 0; $i -lt $n; $i++) { $rx.Add($tmp[$i]) }
    }
    while ($rx.Count -ge 5) {
        if ($rx[0] -ne 0x6D -or $rx[1] -ne 0x63) { $rx.RemoveAt(0); continue }
        $len = [int]$rx[2]
        if ($len -gt 64) { $rx.RemoveAt(0); continue }
        $total = 3 + $len + 2
        if ($rx.Count -lt $total) { break }
        $arr = $rx.GetRange(0, $total).ToArray()
        $crc = Get-Crc16 ($arr[0..(2 + $len)])
        $got = [int]$arr[3 + $len] -bor ([int]$arr[4 + $len] -shl 8)
        if ($crc -ne $got) { $rx.RemoveAt(0); continue }
        if ($len -gt 0) { Handle-Payload ($arr[3..(2 + $len)]) }
        $rx.RemoveRange(0, $total)
    }
}

$spd = [double]$start
if ($spd -lt 0.1) { $spd = 0.1 }
if ($spd -gt 1.0) { $spd = 1.0 }
$k = 1.0
if ($oldwiring) { $k = -1.0 }

$sw = [System.Diagnostics.Stopwatch]::StartNew()
$nextSend = 0.0
$nextStat = 0.0
$lastLine = ''

Write-Output ("---- esp32_wasd  ip={0}:8080  speed={1} oldwiring={2} ----" -f $ip, $spd, $oldwiring.IsPresent)
Write-Output 'Hold W/S=fwd/back  A/D=strafe  Q/E=rotate  Space=brake  Up/Down=speed  Esc=quit'

while ($true) {
    $t = $sw.Elapsed.TotalSeconds

    # VK codes: W=0x57 A=0x41 S=0x53 D=0x44 Q=0x51 E=0x45 Space=0x20
    #           Up=0x26 Down=0x28 Esc=0x1B
    if ([KeyState]::Down(0x1B)) { break }

    if ([KeyState]::Down(0x26)) {
        $spd += $step
        if ($spd -gt 1.0) { $spd = 1.0 }
        Start-Sleep -Milliseconds 120
    }
    if ([KeyState]::Down(0x28)) {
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
    if ([KeyState]::Down(0x20)) { $nx = 0.0; $ny = 0.0; $nw = 0.0 }

    $vx = $nx * $spd
    $vy = $ny * $spd * $k
    $w  = $nw * $spd * $k

    $line = ("vx={0:F2} vy={1:F2} w={2:F2} spd={3:F2}" -f $vx, $vy, $w, $spd)
    if ($line -ne $lastLine) {
        $lastLine = $line
        Write-Output ("  " + $line)
    }

    try {
        if ($t -ge $nextSend) {
            $nextSend = $t + 0.1
            $payload = [byte[]]@(0x01, (To-S8 $vx), (To-S8 $vy), (To-S8 $w))
            $frame = Build-Frame $payload
            $stream.Write($frame, 0, $frame.Length)
        }
        if ($t -ge $nextStat) {
            $nextStat = $t + 0.25
            $frame = Build-Frame ([byte[]]@(0x04))
            $stream.Write($frame, 0, $frame.Length)
        }
    } catch {
        Write-Output 'tcp write failed, exit'
        break
    }
    try { Poll-Frames } catch { }
    Start-Sleep -Milliseconds 5
}

try {
    $z = Build-Frame ([byte[]]@(0x01, 0, 0, 0))
    $stream.Write($z, 0, $z.Length)
    Start-Sleep -Milliseconds 80
    $stream.Write($z, 0, $z.Length)
    Start-Sleep -Milliseconds 120
    $tcp.Close()
} catch { }
Write-Output 'stopped, closed'
