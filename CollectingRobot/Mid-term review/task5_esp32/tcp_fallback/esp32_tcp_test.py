#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32_TCPserver 联调脚本（任务四/五）：电脑用 TCP 给 ESP32 发底盘速度指令，读回四轮速度。

帧格式（和 ESP32_TCPserver/src/codec 一致）：
  'm' 'c' | LEN(1B) | DATA(LEN B) | CRC16/MODBUS(2B, 低字节在前)

DATA 命令（详见 src/control/control.h）：
  0x01 vx vy w  速度指令，vx/vy/w 为 int8 -100..100（100 = 满速 MAX_MPS 0.6m/s）；
                100ms 内至少来一条，500ms 没来 ESP32 自动停
  0x02          急停并锁定                 应答 [0x82, 1]
  0x03          解除急停                   应答 [0x83, 1]
  0x04          查询状态                   应答 [0x84, online, lock, 四轮 int16 小端 mm/s]

用法（电脑先连上 ESP32 所在的 WiFi/热点）：
  python esp32_tcp_test.py <esp32_ip> status
  python esp32_tcp_test.py <esp32_ip> drive 50 0 0 2      # 前进 50% 跑 2 秒
  python esp32_tcp_test.py <esp32_ip> stop                # 急停锁定
  python esp32_tcp_test.py <esp32_ip> resume              # 解除急停
  python esp32_tcp_test.py <esp32_ip> demo                # 前/后/左/右/自转各 1.2 秒
"""
import socket
import struct
import sys
import time

TCP_PORT = 8080
CMD_SET_VELOCITY = 0x01
CMD_STOP = 0x02
CMD_RESUME = 0x03
CMD_GET_STATUS = 0x04
CMD_GET_DEBUG = 0x05
CMD_GET_RAW = 0x06

USAGE = """usage:
  python esp32_tcp_test.py <esp32_ip> status
  python esp32_tcp_test.py <esp32_ip> drive <vx> <vy> <w> <sec>   (vx/vy/w: -100..100)
  python esp32_tcp_test.py <esp32_ip> stop
  python esp32_tcp_test.py <esp32_ip> resume
  python esp32_tcp_test.py <esp32_ip> demo
  python esp32_tcp_test.py <esp32_ip> dbg      (Serial2 rx byte counter)
  python esp32_tcp_test.py <esp32_ip> raw      (first 48 bytes received on Serial2)
"""


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def encode(data):
    body = b"mc" + bytes([len(data)]) + bytes(data)
    return body + struct.pack("<H", crc16(body))


class Link:
    def __init__(self, ip):
        self.sock = socket.create_connection((ip, TCP_PORT), timeout=2.0)
        self.sock.setblocking(False)
        self.rx = b""

    def send(self, data):
        self.sock.sendall(encode(data))

    def poll(self):
        """读走 socket 里现有的数据，返回解出来的 DATA 列表"""
        while True:
            try:
                chunk = self.sock.recv(512)
            except (BlockingIOError, socket.timeout):
                break
            except OSError:
                break
            if not chunk:
                break
            self.rx += chunk

        out = []
        while True:
            i = self.rx.find(b"mc")
            if i < 0:
                self.rx = b""
                break
            self.rx = self.rx[i:]
            if len(self.rx) < 3:
                break
            n = self.rx[2]
            if len(self.rx) < 3 + n + 2:
                break
            frame = self.rx[:3 + n + 2]
            self.rx = self.rx[3 + n + 2:]
            if crc16(frame[:3 + n]) != struct.unpack("<H", frame[3 + n:])[0]:
                continue
            out.append(frame[3:3 + n])
        return out

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


def parse_status(data):
    """状态应答 -> (online, lock, [四轮 mm/s])，不是状态应答返回 None"""
    if len(data) != 11 or data[0] != (CMD_GET_STATUS | 0x80):
        return None
    spd = list(struct.unpack("<4h", data[3:11]))
    return data[1], data[2], spd


def fmt_status(st):
    online, lock, spd = st
    tail = "OK" if online else "--"
    if lock:
        tail += " LOCK"
    return "SPD %d %d %d %d mm/s %s" % (spd[0], spd[1], spd[2], spd[3], tail)


def clamp8(v):
    return max(-100, min(100, int(v)))


def drain_status(link, seconds):
    """读 seconds 秒内的状态应答并打印，返回最后一次状态"""
    st = None
    t0 = time.time()
    while time.time() - t0 < seconds:
        link.send(bytes([CMD_GET_STATUS]))
        time.sleep(0.12)
        for d in link.poll():
            s = parse_status(d)
            if s is not None:
                st = s
                print(fmt_status(st), flush=True)
    return st


def send_zero(link, times=3):
    """连发几条 0 速度，尽快停车"""
    for _ in range(times):
        link.send(struct.pack("<Bbbb", CMD_SET_VELOCITY, 0, 0, 0))
        time.sleep(0.06)


def do_drive(link, vx, vy, w, sec):
    t0 = time.time()
    last_tx = 0.0
    last_req = 0.0
    st = None
    print("drive vx=%d vy=%d w=%d for %.1fs" % (vx, vy, w, sec), flush=True)
    while time.time() - t0 < sec:
        now = time.time()
        if now - last_tx >= 0.1:
            last_tx = now
            link.send(struct.pack("<Bbbb", CMD_SET_VELOCITY, vx, vy, w))
        if now - last_req >= 0.12:
            last_req = now
            link.send(bytes([CMD_GET_STATUS]))
        for d in link.poll():
            s = parse_status(d)
            if s is not None:
                st = s
                print(fmt_status(st), flush=True)
        time.sleep(0.02)
    send_zero(link)
    drain_status(link, 0.45)


def do_stop(link):
    link.send(bytes([CMD_STOP]))
    t0 = time.time()
    while time.time() - t0 < 1.0:
        for d in link.poll():
            if len(d) == 2 and d[0] == (CMD_STOP | 0x80) and d[1] == 1:
                print("stopped: lock=1", flush=True)
                return
        time.sleep(0.02)
    print("no stop reply", flush=True)


def do_resume(link):
    link.send(bytes([CMD_RESUME]))
    t0 = time.time()
    while time.time() - t0 < 1.0:
        for d in link.poll():
            if len(d) == 2 and d[0] == (CMD_RESUME | 0x80) and d[1] == 1:
                print("resumed: lock=0", flush=True)
                return
        time.sleep(0.02)
    print("no resume reply", flush=True)


def parse_debug(data):
    if len(data) == 5 and data[0] == (CMD_GET_DEBUG | 0x80):
        return struct.unpack("<I", data[1:5])[0]
    return None


def do_dbg(link):
    t0 = time.time()
    last = None
    while time.time() - t0 < 1.5:
        link.send(bytes([CMD_GET_DEBUG]))
        time.sleep(0.15)
        for d in link.poll():
            v = parse_debug(d)
            if v is not None:
                last = v
                print("Serial2 rx_bytes = %d" % v, flush=True)
    if last is None:
        print("no debug reply", flush=True)


def do_raw(link):
    t0 = time.time()
    while time.time() - t0 < 1.5:
        link.send(bytes([CMD_GET_RAW]))
        time.sleep(0.15)
        for d in link.poll():
            if len(d) >= 1 and d[0] == (CMD_GET_RAW | 0x80):
                body = bytes(d[1:])
                print("raw_len = %d" % len(body), flush=True)
                if body:
                    print("HEX:", " ".join("%02X" % b for b in body), flush=True)
                    print("ASC:", "".join(chr(b) if 32 <= b < 127 else "." for b in body), flush=True)
                return
    print("no raw reply", flush=True)


def do_demo(link):
    segs = [
        ("fwd   50%", 50, 0, 0),
        ("back  50%", -50, 0, 0),
        ("left  50%", 0, 50, 0),
        ("right 50%", 0, -50, 0),
        ("ccw   50%", 0, 0, 50),
    ]
    for name, vx, vy, w in segs:
        print("--- %s ---" % name, flush=True)
        do_drive(link, vx, vy, w, 1.2)
    drain_status(link, 0.3)


def main():
    if len(sys.argv) < 3:
        print(USAGE)
        return 1
    ip = sys.argv[1]
    cmd = sys.argv[2].lower()

    link = Link(ip)
    print("connected %s:%d" % (ip, TCP_PORT), flush=True)
    try:
        if cmd == "status":
            st = drain_status(link, 0.5)
            if st is None:
                print("no status reply", flush=True)
        elif cmd == "drive":
            if len(sys.argv) < 7:
                print(USAGE)
                return 1
            do_drive(link, clamp8(sys.argv[3]), clamp8(sys.argv[4]),
                     clamp8(sys.argv[5]), float(sys.argv[6]))
        elif cmd == "stop":
            do_stop(link)
        elif cmd == "resume":
            do_resume(link)
        elif cmd == "demo":
            do_demo(link)
        elif cmd == "dbg":
            do_dbg(link)
        elif cmd == "raw":
            do_raw(link)
        else:
            print(USAGE)
            return 1
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
