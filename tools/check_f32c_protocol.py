#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
F32C (WHEELTEC 无刷云台) 协议对拍工具
=====================================
对照 src/f32c_gimbal.c 的发送与接收逻辑, 用纯 Python 镜像一遍,
验证: 帧封装 / XOR-BCC 校验 / 速度大端 int16 RPM / 9 字节反馈帧解析。

运行:
    python tools/check_f32c_protocol.py
"""

HEADER = 0x7A
TAIL   = 0x7B

# 命令字 (与 f32c_gimbal.h 一致)
CMD_DISABLE = 0x05
CMD_ENABLE  = 0x06
CMD_MODE    = 0x00
CMD_SPEED   = 0x01
CMD_ACC     = 0x07
CMD_FEEDBACK = 0x0E

MODE_SPEED = 0x0000
FB_SPEED   = 0x00

ADDR_YAW   = 0x01
ADDR_PITCH = 0x02


def bcc(data: bytes) -> int:
    """XOR 校验 (含帧头)"""
    v = 0
    for b in data:
        v ^= b
    return v & 0xFF


def build_frame(addr: int, cmd: int, data: bytes) -> bytes:
    """镜像 F32C_SendFrame(): 0x7A|ADDR|CMD|DATA|BCC|0x7B"""
    body = bytes([HEADER, addr, cmd]) + data
    return body + bytes([bcc(body), TAIL])


def speed_bytes(rpm: int) -> bytes:
    """int16 大端有符号 (与 F32C_SetSpeed 一致)"""
    return bytes([(rpm >> 8) & 0xFF, rpm & 0xFF])


def mode_bytes(mode: int) -> bytes:
    return bytes([(mode >> 8) & 0xFF, mode & 0xFF])


def build_feedback_frame(addr: int, ftype: int, value_int32: int) -> bytes:
    """9 字节反馈帧: 0x7A|ADDR|TYPE|D0..D3|BCC|0x7B (int32 大端)"""
    d = value_int32.to_bytes(4, "big", signed=True)
    body = bytes([HEADER, addr, ftype]) + d
    return body + bytes([bcc(body), TAIL])


# ---- 反馈解析状态机 (镜像 F32C_ParseRxByte) ----
class FeedbackParser:
    def __init__(self):
        self.buf = bytearray()
        self.state = 0  # 0头 1地址 2类型 3数据(4B) 4校验 5尾
        self.last = None

    def feed(self, b: int) -> bool:
        if self.state == 0:
            if b == HEADER:
                self.buf = bytearray([b]); self.state = 1
        elif self.state == 1:
            if b in (ADDR_YAW, ADDR_PITCH):
                self.buf.append(b); self.state = 2
            else:
                self.state = 0
        elif self.state == 2:
            if b <= 0x04:
                self.buf.append(b); self.state = 3
            else:
                self.state = 0
        elif self.state == 3:
            self.buf.append(b)
            if len(self.buf) >= 7:   # 头+地址+类型+4数据
                self.state = 4
        elif self.state == 4:
            self.buf.append(b); self.state = 5
        elif self.state == 5:
            if b == TAIL and bcc(self.buf[:7]) == self.buf[7]:
                addr = self.buf[1]; ftype = self.buf[2]
                val = int.from_bytes(self.buf[3:7], "big", signed=True)
                self.last = (addr, ftype, val)
                self.state = 0
                return True
            self.state = 0
        return False


def main():
    print("=== F32C 指令帧 对拍 ===")
    cases = [
        ("Disable(Yaw)",  build_frame(ADDR_YAW,   CMD_DISABLE, b"")),
        ("SetAcc 75",     build_frame(ADDR_YAW,   CMD_ACC,     bytes([0, 75]))),
        ("Enable(Yaw)",   build_frame(ADDR_YAW,   CMD_ENABLE,  b"")),
        ("SetMode SPEED", build_frame(ADDR_YAW,   CMD_MODE,    mode_bytes(MODE_SPEED))),
        ("SetSpeed 0",    build_frame(ADDR_YAW,   CMD_SPEED,   speed_bytes(0))),
        ("SetSpeed -30",  build_frame(ADDR_PITCH, CMD_SPEED,   speed_bytes(-30))),
        ("SetSpeed +300", build_frame(ADDR_PITCH, CMD_SPEED,   speed_bytes(300))),
    ]
    ok = True
    for name, f in cases:
        # 重算 BCC 校验
        calc = bcc(f[:-2])
        tail_ok = f[-1] == TAIL and f[-2] == calc and f[0] == HEADER
        ok &= tail_ok
        print(f"  {name:14s} -> {' '.join(f'{x:02X}' for x in f)}  "
              f"{'OK' if tail_ok else 'BAD'}")

    print("\n=== F32C 反馈帧 解析 对拍 ===")
    # 速度反馈: 地址1, TYPE=速度, 值=-30 RPM (int16 in int32)
    fb = build_feedback_frame(ADDR_YAW, FB_SPEED, -30)
    print(f"  反馈帧(-30RPM) -> {' '.join(f'{x:02X}' for x in fb)}")
    p = FeedbackParser()
    got = None
    for b in fb:
        if p.feed(b):
            got = p.last
    exp = (ADDR_YAW, FB_SPEED, -30)
    fb_ok = got == exp
    ok &= fb_ok
    print(f"  解析结果={got}  期望={exp}  {'OK' if fb_ok else 'BAD'}")

    print("\n" + ("全部通过 ✅" if ok else "存在错误 ❌"))


if __name__ == "__main__":
    main()
