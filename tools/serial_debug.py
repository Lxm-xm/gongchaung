#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
serial_debug.py —— 没有上位机时，用 PC 串口给下位机发指令、看位姿

用法：
    python tools/serial_debug.py                 # 自动列出串口，让你选
    python tools/serial_debug.py COM5            # 直接指定串口
    python tools/serial_debug.py COM5 --baud 115200
    python tools/serial_debug.py --selftest      # 不带硬件，验证组帧对不对

进交互界面后，输入下面这些短命令（回车执行）：

    s               START（开始任务）
    p               PAUSE（暂停）
    r               RESUME（继续）
    a               ABORT（中止，急停用这个）
    c               CLEAR（清空）
    h               HOLD（原地别动）
    g X Y [YAW]    走一个点，例如  g 300 0 0
    go X Y [YAW]   同上（别名）
    m 1 1000 0 0 ； 1 2000 0 90     多段多点（分号分隔，分号前是段号）
    v DX DY        视觉对位偏移，例如  v -12 8
    t              显示当前状态一帧
    ?              帮助
    q              退出

★ 车会真的动。第一次一定先架起来（四轮离地）。
"""

import sys
import time
import argparse
import threading

# ─────────────── 协议常量（和 frame.h 保持一致） ───────────────

FRAME_MAGIC0 = 0xAA
FRAME_MAGIC1 = 0x55
FRAME_VERSION = 0x01

MSG_TASK_CODE = 0x10
MSG_STAGE_PLAN = 0x11
MSG_WAYPOINT_ADD = 0x12
MSG_MISSION_CMD = 0x13
MSG_HEARTBEAT = 0x14
MSG_VISION_ADJUST = 0x15

MSG_POSE = 0x80
MSG_EVENT = 0x81
MSG_ACK = 0x82
MSG_CAN_DIAG = 0x85
MSG_SERVO_ST = 0x86
MSG_SERVO_CMD = 0x16

CMD_START, CMD_PAUSE, CMD_RESUME, CMD_ABORT, CMD_CLEAR, CMD_HOLD = 1, 2, 3, 4, 5, 6

EVT_NAMES = {
    0: "心跳", 1: "到位", 2: "段完成", 3: "抓取成功", 4: "放置成功",
    5: "停稳", 6: "故障", 7: "全部完成", 9: "对位完成",
}
STATE_NAMES = {0: "IDLE", 1: "RUN", 2: "HOLD", 3: "DONE", 4: "FAULT"}
ACK_NAMES = {0: "成功", 1: "状态不允许", 2: "载荷不对", 3: "未知命令"}


# ─────────────── 组帧 ───────────────

def crc16(data: bytes) -> int:
    """CRC16-CCITT（初值 0xFFFF，多项式 0x1021，不反射）"""
    crc = 0xFFFF
    for ch in data:
        crc ^= ch << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


class FrameBuilder:
    """负责组帧并维护发送序号"""

    def __init__(self):
        self.seq = 0

    def build(self, mtype: int, payload: bytes = b"") -> bytes:
        body = bytes([FRAME_VERSION, mtype,
                      self.seq & 0xFF, (self.seq >> 8) & 0xFF,
                      len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + payload
        c = crc16(body)
        out = bytes([FRAME_MAGIC0, FRAME_MAGIC1]) + body + bytes([c & 0xFF, c >> 8])
        self.seq = (self.seq + 1) & 0xFFFF
        return out

    # ---- 具体命令 ----
    def mission_cmd(self, cmd: int) -> bytes:
        return self.build(MSG_MISSION_CMD, bytes([cmd]))

    def stage_plan(self, points, stage=0, action=1,
                   colors=(0, 0, 0), rings=(0, 0, 0)) -> bytes:
        """points: [(x, y, yaw_deg, flags), ...]"""
        hdr = bytes([stage & 0xFF, action & 0xFF, len(points) & 0xFF, 0,
                     colors[0], colors[1], colors[2],
                     rings[0], rings[1], rings[2], 0, 0])
        body = bytearray(hdr)
        for (x, y, yaw, flags) in points:
            xi = int(round(x))
            yi = int(round(y))
            yi_yaw = int(round(yaw * 10))          # 0.1°
            body += bytes([xi & 0xFF, (xi >> 8) & 0xFF])
            body += bytes([yi & 0xFF, (yi >> 8) & 0xFF])
            body += bytes([yi_yaw & 0xFF, (yi_yaw >> 8) & 0xFF])
            body += bytes([flags & 0xFF, 0])
        return self.build(MSG_STAGE_PLAN, bytes(body))

    def servo_cmd(self, sid: int, deg: float) -> bytes:
        """舵机角度指令：id(1) + deg(2, int16, 0.1°)"""
        d = int(round(deg * 10.0))
        return self.build(MSG_SERVO_CMD,
                          bytes([sid & 0xFF, d & 0xFF, (d >> 8) & 0xFF]))

    def vision_adjust(self, dx, dy, flags=0) -> bytes:
        dxi, dyi = int(dx), int(dy)
        p = bytes([dxi & 0xFF, (dxi >> 8) & 0xFF,
                   dyi & 0xFF, (dyi >> 8) & 0xFF, flags & 0xFF, 0])
        return self.build(MSG_VISION_ADJUST, p)


# ─────────────── 拆帧 ───────────────

class FrameParser:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        """喂入字节，返回解析出的帧列表 [(type, seq, payload)]"""
        self.buf += data
        frames = []
        while True:
            i = self.buf.find(bytes([FRAME_MAGIC0, FRAME_MAGIC1]))
            if i < 0:
                self.buf.clear()
                break
            if len(self.buf) < i + 8:
                del self.buf[:i]
                break
            ln = self.buf[i + 6] | (self.buf[i + 7] << 8)
            if len(self.buf) < i + 10 + ln:
                del self.buf[:i]
                break
            f = bytes(self.buf[i:i + 10 + ln])
            del self.buf[:i + 10 + ln]
            if crc16(f[2:-2]) != (f[-2] | (f[-1] << 8)):
                continue
            frames.append((f[3], f[4] | (f[5] << 8), f[8:8 + ln]))
        return frames


def decode_pose(p: bytes):
    import struct
    return struct.unpack("<hhhhhBBBBH", p)


# ─────────────── 交互 ───────────────

class App:
    def __init__(self, ser, builder, parser):
        self.ser = ser
        self.fb = builder
        self.fp = parser
        self.last_pose_print = 0.0
        self.last_pose = None
        self.last_hb = None                  # 最近一帧心跳（t 命令用）
        self.last_diag = None                # 最近一帧 CAN 诊断（t 命令用）
        self.servo_ang = [0.0, 0.0, 0.0, 0.0]  # 四路舵机当前角度（SERVO_ST）
        self.lock = threading.Lock()
        self.hb_stop = threading.Event()
        self.hb_count = 0                    # 已发心跳次数（判断心跳线程还活着）
        self.watch = False                   # 实时刷屏开关（默认关，否则打字会被冲掉）
        self.rx_stop = threading.Event()

    # ---- 发 ----
    def send(self, frame: bytes, note=""):
        with self.lock:
            self.ser.write(frame)
            self.ser.flush()
        print("  -> 已发送 %-14s %s" % (note, " ".join("%02X" % b for b in frame)))
        # 应答由后台 rx_loop 打印，这里不用再 drain

    def heartbeat_loop(self, period=0.3):
        """后台每 300ms 发一次上位机心跳。

        为什么需要：下位机有断链看门狗 —— RUN 状态下 1.5 秒收不到任何帧，
        会自动切到 HOLD 并停车。手打命令根本来不及，
        所以必须像真上位机一样持续发心跳。
        """
        while not self.hb_stop.is_set():
            try:
                with self.lock:
                    self.ser.write(self.fb.build(MSG_HEARTBEAT))
                    self.ser.flush()
                self.hb_count += 1
            except Exception as e:
                # ★不能默默退出：心跳一停，下位机 60 秒后就会判定断链进 HOLD，
                #   到时候你会看到"车不动 + fault=0x...01"，却不知道是工具没发。
                self.emit("  [!] 心跳线程异常停止：%s（下位机会在 60s 后判定断链）" % e)
                return
            time.sleep(period)

    def rx_loop(self):
        """后台收帧线程。

        为什么必须单独开线程：
            主线程用 input() 等你敲命令，input() 会一直阻塞；
            如果收数据也放主线程，POSE 只会在你敲回车的那一瞬间被处理，
            屏幕上就"只刷一条"。所以收和输入必须分开。
        """
        while not self.rx_stop.is_set():
            try:
                n = self.ser.in_waiting
                if n:
                    for mtype, seq, payload in self.fp.feed(self.ser.read(n)):
                        self.on_frame(mtype, seq, payload)
                else:
                    time.sleep(0.01)
            except Exception:
                return

    # ---- 收 ----
    def drain(self, seconds=0.0):
        end = time.time() + seconds
        while True:
            n = self.ser.in_waiting
            if n:
                for mtype, seq, payload in self.fp.feed(self.ser.read(n)):
                    self.on_frame(mtype, seq, payload)
            if time.time() >= end:
                break
            time.sleep(0.01)

    def emit(self, text):
        """打印一行，并把 "> " 提示符重新画到底部。

        为什么需要：主线程用 input("> ") 等你敲命令，提示符只打印一次；
        后台接收线程一输出，提示符就被顶到上面滚走了，看起来"没有 > "。
        所以每次输出后都重画一遍提示符。
        """
        sys.stdout.write("\r" + " " * 78 + "\r")    # 清掉当前行残留
        sys.stdout.write(text + "\n")
        sys.stdout.write("> ")
        sys.stdout.flush()

    def on_frame(self, mtype, seq, payload):
        if mtype == MSG_POSE and len(payload) == 16:
            x, y, yaw, vx, vy, st, sg, enc, imu, flt = decode_pose(payload)
            self.last_pose = (x, y, yaw, st, sg, enc, imu, flt)
            now = time.time()
            # 下位机现在是 10Hz 发 POSE；w 打开时按 10Hz 显示，才看得清转动过程
            if self.watch and (now - self.last_pose_print >= 0.1):
                self.last_pose_print = now
                self.emit("  [POSE ] x=%6d y=%6d yaw=%7.1f  state=%-5s enc=0x%X imu=%d raw=%6d iyaw=%7.1f fault=0x%04X"
                          % (x, y, yaw / 10.0, STATE_NAMES.get(st, str(st)), enc, imu, vx, vy / 10.0, flt))
        elif mtype == MSG_EVENT and len(payload) >= 10 and payload[0] == 0:
            # 心跳（v14 起）：rx16 / ok16 / state / nav / rxstate / rst / enc
            rx16 = payload[1] | (payload[2] << 8)
            ok16 = payload[3] | (payload[4] << 8)
            self.last_hb = (rx16, ok16, payload[5], payload[6], payload[7], payload[8], payload[9])
            if self.watch:
                self.emit("  [心跳] rx=%5d ok=%5d | state=%d nav=%3d rxst=0x%02X rst=0x%02X enc=0x%X"
                          % (rx16, ok16, payload[5], payload[6], payload[7], payload[8], payload[9]))
        elif mtype == MSG_EVENT and len(payload) >= 1:
            evt = payload[0]
            a1 = payload[1] if len(payload) > 1 else 0
            a2 = payload[2] if len(payload) > 2 else 0
            # 重要事件（到位/段完成/抓放/停稳/故障/完成）：永远打印
            self.emit("  [EVENT] %-8s arg1=%d arg2=%d"
                      % (EVT_NAMES.get(evt, "evt%d" % evt), a1, a2))
        elif mtype == MSG_CAN_DIAG and len(payload) >= 8:
            # TEC/REC/LEC/发送失败/四台回包计数
            self.last_diag = tuple(payload[:8])
            if self.watch:
                lec_names = {0: "无", 1: "填充", 2: "格式", 3: "应答", 4: "位1", 5: "位0", 6: "CRC"}
                self.emit("  [DIAG ] TEC=%-3d REC=%-3d LEC=%s 发送失败=%-3d | 回包 FL=%-3d FR=%-3d RL=%-3d RR=%-3d"
                          % (payload[0], payload[1], lec_names.get(payload[3], payload[3]),
                             payload[2], payload[4], payload[5], payload[6], payload[7]))
        elif mtype == MSG_SERVO_ST and len(payload) >= 8:
            self.servo_ang = [struct.unpack_from("<h", payload, k * 2)[0] / 10.0
                              for k in range(4)]
            if self.watch:
                self.emit("  [SERVO] 物料台=%.1f°  雷达=%.1f°  云台=%.1f°  夹取=%.1f°"
                          % tuple(self.servo_ang))
        elif mtype == MSG_ACK and len(payload) == 4:
            req_seq = payload[0] | (payload[1] << 8)
            t = payload[2]
            res = payload[3]
            # 心跳(0x14)的 ACK 每秒两条，纯噪音，不打印
            if t == MSG_HEARTBEAT:
                return
            self.emit("  [ACK  ] 命令=0x%02X 请求seq=%d 结果=%s"
                      % (t, req_seq, ACK_NAMES.get(res, res)))

    # ---- 命令 ----
    def cmd_start(self):   self.send(self.fb.mission_cmd(CMD_START), "START")
    def cmd_pause(self):   self.send(self.fb.mission_cmd(CMD_PAUSE), "PAUSE")
    def cmd_resume(self):  self.send(self.fb.mission_cmd(CMD_RESUME), "RESUME")
    def cmd_abort(self):   self.send(self.fb.mission_cmd(CMD_ABORT), "ABORT")
    def cmd_clear(self):   self.send(self.fb.mission_cmd(CMD_CLEAR), "CLEAR")
    def cmd_hold(self):    self.send(self.fb.mission_cmd(CMD_HOLD), "HOLD")

    def cmd_go(self, x, y, yaw=0.0, flags=1):
        f = self.fb.stage_plan([(x, y, yaw, flags)])
        self.send(f, "航点(%.0f,%.0f,%.1f°)" % (x, y, yaw))

    def cmd_servo(self, sid, deg):
        names = ["物料台", "雷达伸缩", "云台", "夹取"]
        n = names[sid] if 0 <= sid < len(names) else str(sid)
        self.send(self.fb.servo_cmd(sid, deg), "舵机 %s -> %.1f°" % (n, deg))

    def cmd_move(self, dx, dy):
        self.send(self.fb.vision_adjust(dx, dy), "视觉偏移(%d,%d)" % (dx, dy))

    def print_state(self):
        if self.last_pose:
            x, y, yaw, st, sg, enc, imu, flt = self.last_pose
            print("  当前: x=%d y=%d yaw=%.1f state=%s enc=0x%X fault=0x%04X"
                  % (x, y, yaw / 10.0, STATE_NAMES.get(st, st), enc, flt))
        else:
            print("  还没收到 POSE 帧（检查接线/波特率）")
        a = self.servo_ang
        print("  舵机: 物料台=%.1f° 雷达=%.1f° 云台=%.1f° 夹取=%.1f°"
              % (a[0], a[1], a[2], a[3]))
        print("  PC 心跳已发 %d 次（停了就说明心跳线程挂了）" % self.hb_count)
        if self.last_hb:
            rx, ok, st, nav, rxst, rst, enc = self.last_hb
            print("  下位机: rx=%d(收字节) ok=%d(好帧) state=%d nav=%d(航点数) rxst=0x%02X rst=0x%02X enc=0x%X"
                  % (rx, ok, st, nav, rxst, rst, enc))
            if rxst == 0x20:
                print("    rxst=0x20 → 接收已武装（READY）")
            elif rxst == 0x22:
                print("    rxst=0x22 → 正在收（BUSY_RX），正常")
            else:
                print("    rxst=0x%02X → 接收没武装好（固件问题）" % rxst)
            if rx == 0:
                print("    ★rx=0：一个字节都没收到 → 查 TX 接线（DAPLink TX → PA10）+ 共地")
            names = []
            for bit, name in ((0x01, "上电"), (0x02, "复位脚"), (0x04, "掉电BOR"),
                              (0x08, "软件"), (0x10, "独立看门狗"), (0x20, "窗口看门狗"),
                              (0x40, "低功耗")):
                if rst & bit:
                    names.append(name)
            if rst == 0:
                print("    rst=0x00（本次启动没读到复位原因）")
            else:
                print("    上次启动原因: %s" % " + ".join(names))
        else:
            print("  （还没收到心跳帧）")


HELP = """
命令：
  s / p / r / a / c / h   START / PAUSE / RESUME / ABORT / CLEAR / HOLD
  g X Y [YAW]             走一个点（YAW 单位：度，默认 0）
  sq [边长] [X0] [Y0]     走一个正方形（默认 1000mm，从原点起）
  m 段 点1 ； 段 点2 ...   多点下发，例： m 0 1 300 0 0 ； 0 1 600 0 0
  v DX DY                 视觉对位偏移（车体系，mm）
  sv ID DEG               舵机角度：0=物料台 1=雷达伸缩 2=云台 3=夹取，例：sv 3 45
  t                       打印当前状态
  w                       实时显示开/关（默认关，打字不会被打断）
  ?                       帮助
  q                       退出
"""


def parse_multi(text: str):
    """解析 '段 动作 x y yaw ; 段 动作 x y yaw' 形式"""
    groups = {}
    for chunk in text.split(";"):
        chunk = chunk.strip()
        if not chunk:
            continue
        parts = chunk.split()
        if len(parts) < 5:
            raise ValueError("格式：段 动作 x y yaw")
        stage = int(parts[0]); action = int(parts[1])
        x, y, yaw = float(parts[2]), float(parts[3]), float(parts[4])
        flags = int(parts[5]) if len(parts) > 5 else 1
        groups.setdefault((stage, action), []).append((x, y, yaw, flags))
    return groups


def selftest():
    fb = FrameBuilder()
    ref = "AA 55 01 13 00 00 01 00 01 DA BA"
    got = " ".join("%02X" % b for b in fb.mission_cmd(CMD_START))
    print("START 帧 :", got)
    print("参考     :", ref)
    print("结果     :", "PASS" if got == ref else "FAIL")

    fb2 = FrameBuilder()
    plan = " ".join("%02X" % b for b in fb2.stage_plan([(300, 0, 0.0, 1)]))
    print("\n走 300mm :", plan)

    p = FrameParser()
    frames = p.feed(bytes.fromhex(ref.replace(" ", "")))
    print("\n拆帧自测 :", frames)
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", help="串口号，如 COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--selftest", action="store_true", help="不连硬件，只验证组帧/拆帧")
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        print("缺少 pyserial，请先运行： python -m pip install pyserial")
        return 1

    port = args.port
    if not port:
        ports = list(list_ports.comports())
        if not ports:
            print("没找到任何串口，请插上 USB-TTL")
            return 1
        print("可用串口：")
        for i, p in enumerate(ports):
            print("  [%d] %-6s %s" % (i, p.device, p.description))
        sel = input("选择序号（直接回车选 0）： ").strip() or "0"
        port = ports[int(sel)].device

    ser = serial.Serial(port, args.baud, timeout=0)
    print("已打开 %s @ %d 8N1" % (port, args.baud))
    print(HELP)

    app = App(ser, FrameBuilder(), FrameParser())
    hb = threading.Thread(target=app.heartbeat_loop, daemon=True)
    hb.start()
    app_rx = threading.Thread(target=app.rx_loop, daemon=True)
    app_rx.start()
    print("后台心跳已启动（每 300ms 一次，防止断链看门狗停车）")

    try:
        while True:
            # 提示符自己画：input 不带参数，避免"后台输出 + input 各画一次"变成 > >。
            sys.stdout.write("> ")
            sys.stdout.flush()
            line = input().strip()
            if not line:
                continue
            parts = line.split()
            op = parts[0].lower()

            try:
                if op == "q":
                    break
                elif op == "s":
                    app.cmd_start()
                elif op == "p":
                    app.cmd_pause()
                elif op == "r":
                    app.cmd_resume()
                elif op == "a":
                    app.cmd_abort()
                elif op == "c":
                    app.cmd_clear()
                elif op == "h":
                    app.cmd_hold()
                elif op == "g":
                    x = float(parts[1]); y = float(parts[2])
                    yaw = float(parts[3]) if len(parts) > 3 else 0.0
                    app.cmd_go(x, y, yaw)
                elif op == "sq":
                    L  = float(parts[1]) if len(parts) > 1 else 1000.0
                    x0 = float(parts[2]) if len(parts) > 2 else 0.0
                    y0 = float(parts[3]) if len(parts) > 3 else 0.0
                    pts = [(x0 + L, y0,      0.0, 1),
                           (x0 + L, y0 + L, 90.0, 1),
                           (x0,     y0 + L, 180.0, 1),
                           (x0,     y0,    -90.0, 1)]
                    app.send(app.fb.stage_plan(pts, stage=0, action=1),
                             "正方形 边长%.0f" % L)
                elif op == "m":
                    text = line[len(parts[0]):]
                    for (stage, action), pts in parse_multi(text).items():
                        app.send(app.fb.stage_plan(pts, stage=stage, action=action),
                                 "段%d 共%d点" % (stage, len(pts)))
                elif op == "v":
                    app.cmd_move(int(parts[1]), int(parts[2]))
                elif op == "sv":
                    app.cmd_servo(int(parts[1]), float(parts[2]))
                elif op == "t":
                    app.print_state()
                elif op == "w":
                    app.watch = not app.watch
                    print("实时显示：%s" % ("开（POSE/心跳会持续打印，打字可能被冲掉）"
                                          if app.watch else "关（只看命令结果和事件）"))
                elif op == "?":
                    print(HELP)
                else:
                    print("未知命令，输入 ? 看帮助")
            except (IndexError, ValueError) as e:
                print("参数错误：%s" % e)
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        try:
            app.hb_stop.set()      # 先停心跳，避免它在关闭后还写串口
            app.rx_stop.set()      # 再停接收线程
            time.sleep(0.05)
            app.cmd_abort()        # 退出前发一次 ABORT，安全
            print("已发送 ABORT（保险）")
        except Exception:
            pass
        ser.close()
        print("串口已关闭")
    return 0


if __name__ == "__main__":
    sys.exit(main())
