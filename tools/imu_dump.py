#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
imu_dump.py —— 直接看陀螺仪吐出来的原始字节（不经过单片机）

用途：
    yaw 乱跳时，先确认模块到底在发什么帧、字段在哪个位置。

用法：
    python tools/imu_dump.py COM5
    python tools/imu_dump.py COM5 --baud 115200
    python tools/imu_dump.py COM5 --raw        # 只打十六进制，不做解析

接线（把陀螺仪直接接到 USB-TTL / DAPLink 的串口，不经过板子）：
    陀螺仪 TX  → USB-TTL RX
    陀螺仪 GND → GND
    5V/3.3V    → 按模块标注
"""

import sys
import time
import argparse

FRAME_LEN = 11
TYPE_NAMES = {
    0x51: "时间",
    0x52: "加速度",
    0x53: "角速度",
    0x54: "角度",
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--raw", action="store_true", help="只打原始十六进制")
    ap.add_argument("--seconds", type=float, default=3.0)
    args = ap.parse_args()

    try:
        import serial
    except ImportError:
        print("缺少 pyserial： python -m pip install pyserial")
        return 1

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.1)
    except Exception as e:
        print("打不开 %s：%s" % (args.port, e))
        return 1

    print("已打开 %s @ %d，采集 %.0f 秒…" % (args.port, args.baud, args.seconds))
    print("（陀螺仪请保持静止，方便对照）\n")

    buf = bytearray()
    end = time.time() + args.seconds
    frames = 0
    bad = 0

    while time.time() < end:
        data = ser.read(64)
        if not data:
            continue

        if args.raw:
            print(" ".join("%02X" % b for b in data))
            continue

        buf += data
        while True:
            if not buf:
                break
            if buf[0] != 0x55:
                # 丢掉非帧头字节，但打出来（说明有杂字节）
                print("  杂字节: %02X" % buf[0])
                del buf[0]
                continue
            if len(buf) < FRAME_LEN:
                break

            f = bytes(buf[:FRAME_LEN])
            del buf[:FRAME_LEN]

            checksum = sum(f[:10]) & 0xFF
            if checksum != f[10]:
                bad += 1
                print("  校验错: %s（算得 %02X，帧里 %02X）"
                      % (" ".join("%02X" % b for b in f), checksum, f[10]))
                continue

            frames += 1
            t = f[1]
            name = TYPE_NAMES.get(t, "未知0x%02X" % t)

            def s16(idx):
                v = f[idx] | (f[idx + 1] << 8)
                return v - 0x10000 if v >= 0x8000 else v

            extra = ""
            if t == 0x54:
                # 角度帧：d0..d1 roll, d2..d3 pitch, d4..d5 yaw（LSB = 180/32768）
                extra = " → roll=%7.2f pitch=%7.2f yaw=%7.2f" % (
                    s16(2) * 180.0 / 32768, s16(4) * 180.0 / 32768, s16(6) * 180.0 / 32768)
            elif t == 0x53:
                # 角速度帧：d0..d1 wx, d2..d3 wy, d4..d5 wz（LSB = 2000/32768）
                extra = " → wx=%8.2f wy=%8.2f wz=%8.2f" % (
                    s16(2) * 2000.0 / 32768, s16(4) * 2000.0 / 32768, s16(6) * 2000.0 / 32768)

            print("  %-6s 原始: %s%s" % (name, " ".join("%02X" % b for b in f), extra))

    ser.close()
    print("\n合计：有效帧 %d，校验错 %d" % (frames, bad))
    if frames == 0 and bad == 0:
        print("★ 一个字节都没收到：查 TX/RX 接线、波特率、供电")
    elif frames == 0:
        print("★ 有数据但帧头/校验都不对：波特率不匹配，或不是 WitMotion 协议")
    return 0


if __name__ == "__main__":
    sys.exit(main())
