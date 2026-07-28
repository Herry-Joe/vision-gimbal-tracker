#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
协议验证工具: 镜像 K230(K230) 组帧 与 STM32 解帧逻辑, 用于对拍。

用法:
    python check_protocol.py            # 跑内置示例
    python check_protocol.py 120 -30 80 # 自定义 ex ey size, 打印帧 + 解析回读

帧格式 (K230 -> STM32, 10 字节, 多字节大端序/高字节在前):
    0x3C 0x3B | TYPE | EX_H EX_L | EY_H EY_L | SZ_H SZ_L | CRC8
CRC8: 多项式 0x07, 初值 0x00, 无反射 (与 face_detect_yunet.py / uart_receiver.c 一致)
"""

FRAME_H = 0x3C
FRAME_L = 0x3B


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def build_frame(valid: bool, ex: int, ey: int, size: int) -> bytes:
    f = bytearray(10)
    f[0] = FRAME_H
    f[1] = FRAME_L
    f[2] = 0x01 if valid else 0x00
    f[3] = (ex >> 8) & 0xFF
    f[4] = ex & 0xFF
    f[5] = (ey >> 8) & 0xFF
    f[6] = ey & 0xFF
    f[7] = (size >> 8) & 0xFF
    f[8] = size & 0xFF
    f[9] = crc8(bytes(f[2:9]))
    return bytes(f)


def parse_frame(frame: bytes):
    """镜像 STM32 uart_receiver.c 的解帧 + CRC 校验, 返回 dict 或抛异常。
    多字节字段为大端序(高字节在前), 与 STM32 (hi<<8)|lo 一致。"""
    if len(frame) != 10:
        raise ValueError("长度必须为 10 字节, 实际 %d" % len(frame))
    if frame[0] != FRAME_H or frame[1] != FRAME_L:
        raise ValueError("帧头错误")
    calc = crc8(bytes(frame[2:9]))
    if calc != frame[9]:
        raise ValueError("CRC8 校验失败: 计算=0x%02X 收到=0x%02X" % (calc, frame[9]))
    valid = frame[2] == 0x01
    ex = (frame[3] << 8) | frame[4]
    if ex >= 0x8000:
        ex -= 0x10000          # 符号扩展 (int16)
    ey = (frame[5] << 8) | frame[6]
    if ey >= 0x8000:
        ey -= 0x10000
    size = (frame[7] << 8) | frame[8]   # uint16
    return {"valid": valid, "ex": ex, "ey": ey, "size": size}


def demo():
    samples = [
        (True, 120, -30, 80),
        (True, -200, 150, 140),
        (False, 0, 0, 0),
        (True, -32768, 32767, 65535),  # 边界值
    ]
    print("=== K230->STM32 误差帧 对拍 ===")
    for valid, ex, ey, size in samples:
        f = build_frame(valid, ex, ey, size)
        back = parse_frame(f)
        ok = (back["valid"] == valid and back["ex"] == ex
              and back["ey"] == ey and back["size"] == size)
        print("ex=%6d ey=%6d size=%5d -> %s  crc=0x%02X  parse=%s  %s"
              % (ex, ey, size, f.hex(" "), f[9], back, "OK" if ok else "MISMATCH"))


if __name__ == "__main__":
    import sys
    if len(sys.argv) >= 4:
        ex = int(sys.argv[1]); ey = int(sys.argv[2]); size = int(sys.argv[3])
        valid = True
        if len(sys.argv) >= 5:
            valid = sys.argv[4].lower() in ("1", "true", "yes")
        f = build_frame(valid, ex, ey, size)
        print("frame:", f.hex(" "))
        print("crc  : 0x%02X" % f[9])
        print("parse:", parse_frame(f))
    else:
        demo()
