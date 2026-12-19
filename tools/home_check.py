"""只读复核 X42S。只允许发 hp，不生成心跳、启动、停止、参数写入或回零指令。"""
import argparse
import struct
import time
import serial
from serial_debug import (FrameBuilder, FrameParser, MSG_ACK, MSG_POSE, MSG_CRANE_CMD,
                          MSG_CRANE_HOME, MSG_CRANE_ST, MSG_CAN_RAW, MSG_CAN_DIAG,
                          format_can_diag, home_status, home_diag)


def check(port):
    fb, fp = FrameBuilder(), FrameParser()
    fb.seq = time.monotonic_ns() & 0xffff
    last = {}
    ack = {}

    def watch(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            for typ, _, b in fp.feed(port.read(max(1, port.in_waiting))):
                if typ == MSG_ACK and len(b) == 4 and b[2] == MSG_CRANE_CMD:
                    ack[int.from_bytes(b[:2], "little")] = b[3]
                last[typ] = b

    def idle():
        pose = last.get(MSG_POSE, b"")
        st = last.get(MSG_CRANE_ST, b"")
        h = last.get(MSG_CRANE_HOME, b"")
        if len(pose) < 16 or pose[10] != 0 or len(st) < 18 or any(st[10:14]):
            raise RuntimeError("未确认底盘 IDLE 及两轴静止，停止查询")
        if len(h) < 68 or st[8] & 0x30 != 0x30 or any(x & 4 for x in h[:2]):
            raise RuntimeError("未收到新版诊断、轴离线或回零中")
        if any(h[i] in (1, 2) or h[i+3] for i in (36, 52)):
            raise RuntimeError("回零或退出仍在处理中")

    watch(1.2)
    for k, name in enumerate(("5 号升降", "6 号伸缩")):
        idle()
        q = fb.crane_home_params_read(k)
        if q[3] != MSG_CRANE_CMD or q[8:-2] != bytes((7, k)):
            raise RuntimeError("帧内容异常，停止查询")
        seq = int.from_bytes(q[4:6], "little")
        last.clear()
        port.write(q)
        watch(2.1)
        if ack.get(seq) != 0:
            raise RuntimeError(f"{name} 未收到本次查询的成功应答，ACK={ack.get(seq)}")
        idle()
        h = last[MSG_CRANE_HOME]
        base = 36 + 16*k
        print(name, home_status(h[k]), home_diag(h, k))
        if not h[2+k] or h[base+2] not in (2, 6):
            raise RuntimeError("无法核实完整回零参数")
        fields = struct.unpack_from("<BBHIHHHB", h, 4+15*k)
        print("模式=%d 方向=%d 速度=%d rpm 超时=%d ms 检测转速=%d rpm 电流=%d mA 持续=%d ms 上电回零=%d" % fields)
        raw = last.get(MSG_CAN_RAW, b"")
        config = {}
        for off in range(1, len(raw)-12, 13):
            cid, n = struct.unpack_from("<IB", raw, off)
            if cid >> 8 == k+5 and 0 < n <= 8:
                data = raw[off+5:off+5+n]
                print(f"  CAN {cid:03X}", data.hex(" "))
                if data[0] == 0x42:
                    config[cid & 255] = data[1:]
        cfg = b"".join(config.get(i, b"") for i in range(5))
        if len(cfg) == 31 and cfg[:2] == bytes((33, 21)) and cfg[-1] == 107:
            speed, ma, ms = struct.unpack_from(">HHH", cfg, 22)
            print(f"应答模式={cfg[20]} 堵转保护模式={cfg[21]} 检测转速={speed}rpm 电流={ma}mA 时间={ms}ms")
            if cfg[21] and fields[0] == 2 and ma < fields[5]:
                print("注意：堵转保护电流低于碰撞阈值，两者检测时间不同，需结合动作记录判断。")
        if (not h[base+4] or h[base+5] == 255 or h[base+6:base+8] == bytes(2)
                or h[base+8:base+10] == bytes((255,255))):
            raise RuntimeError("驱动配置、状态或退让角缺少回包")
    print("在线掩码 0x%02X" % last[MSG_CRANE_ST][8])
    if MSG_CAN_DIAG in last:
        print(format_can_diag(last[MSG_CAN_DIAG]))
    print("只读查询完成。没有执行回零或写参数。")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("port", help="串口号，如 COM9")
    args = ap.parse_args()
    try:
        with serial.Serial(args.port, 115200, timeout=0.04, write_timeout=0.3) as ser:
            check(ser)
    except (serial.SerialException, RuntimeError) as err:
        ap.exit(1, f"只读检查中止，{err}\n")
