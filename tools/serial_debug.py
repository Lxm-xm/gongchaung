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
import struct
import time
import argparse
import threading
from collections import deque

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
MSG_CRANE_CMD = 0x17
MSG_CRANE_ST = 0x87
MSG_CRANE_HOME = 0x88
MSG_CAN_RAW = 0x89

CMD_START, CMD_PAUSE, CMD_RESUME, CMD_ABORT, CMD_CLEAR, CMD_HOLD = 1, 2, 3, 4, 5, 6

EVT_NAMES = {
    0: "心跳", 1: "到位", 2: "段完成", 3: "抓取成功", 4: "放置成功",
    5: "停稳", 6: "故障", 7: "全部完成", 9: "对位完成",
}
STATE_NAMES = {0: "IDLE", 1: "RUN", 2: "HOLD", 3: "DONE", 4: "FAULT"}
ACK_NAMES = {0: "成功", 1: "状态不允许", 2: "载荷不对", 3: "未知命令"}


CRANE_ACK = {
    0: "主板已受理，执行结果请看 t", 1: "忙、参数不安全或 CAN 提交失败",
    2: "参数越界或长度错误", 4: "非法轴号", 5: "轴忙、离线、未就绪或转速未归零",
    6: "请先 hp 读全参数，等待 t 确认（60 秒内有效）",
    7: "碰撞电流、速度、时间或自动回零设置不安全",
    8: "驱动配置或反馈异常，高速回零需六台在线、两轴静止、2°退让、5000 mA 上限", 9: "CAN 报警，已拒绝回零",
    10: "碰撞回零方向与机械零点不符（5号上升 dir=0，6号缩回 dir=1）",
}
HOME_STATES = ("未发起", "等待启动", "回零中", "驱动已确认完成", "驱动报失败",
               "保护或未就绪", "无进展，已请求退出", "超时，已请求退出",
               "反馈中断", "人工中断", "驱动拒绝或发送失败",
               "未确认启动", "PC 心跳中断", "回零已结束，未收到完成应答")
PARAM_STATES = ("未查询", "等待读取", "读回完整", "分包或校验异常", "读取超时",
                "待回读核对", "回读一致", "回读不一致", "写入被拒绝", "发送失败")


def parse_axis(value):
    names = {"0": 0, "lift": 0, "l": 0, "sx": 0, "1": 1, "ext": 1, "e": 1, "qh": 1}
    key = str(value).lower()
    if key not in names:
        raise ValueError("轴号只能用 0 上下或 1 前后，不能输入 CAN 地址")
    return names[key]


def home_status(v):
    if v == 0xFF:
        return "无新反馈"
    flags = [name for bit, name in ((0x20, "过流保护"), (0x10, "过热保护"),
                                    (8, "回零失败"), (4, "回零中")) if v & bit]
    if not v & 1:
        flags.append("编码器异常")
    if not v & 2:
        flags.append("未校准")
    return "、".join(flags) or "就绪（仅凭状态无法确认回零）"


# 与 bsp/crane_home.c 一致。普通 ch 只启动回零，速度来自驱动器。
MAX_CONTACT_RPM = 90
NORMAL_CONTACT_RPM = 60
FAST_CURRENT_MA = 4000
FAST_STALL_MS = 120
HEARTBEAT_S = 0.1  # 高速碰撞回零时，主板 240 ms 未收到有效帧即中断。


def contact_error(vel, tm, slv, ma, delay, auto):
    # 用户要求：不再按调试保护范围拦截这些回零参数（速度/超时/检测转速/电流/时间/上电回零）
    return ""


# 当前机械安装，方向与 bsp/crane_home.c 中的 Emm_Home 一致。
HOME_TARGETS = ((0, "5号上端"), (1, "6号缩回端"))


# 本车空载、固定退让 2°、从距挡块约 320 脉冲处验证的短程参数。
# 只由 ht 显式临时写入。hp 和 ch 不写配置，接收线程绝不发运动命令。
HOME_TRIALS = ((2, 0, 10, 2600, 5, 1500, 40, 0),
               (2, 1,  5, 3400, 3,  700, 35, 0))


def home_fields(h, k):
    return struct.unpack_from("<BBHIHHHB", h, 4+15*k)


def full_read(h, k):
    if not h or len(h)<68 or h[2+k]!=1:
        return False
    state, fw, motor, limit, retreat = struct.unpack_from("<BxBBHH", h, 38+16*k)
    return state in (2,6) and fw in (1,2) and motor!=255 and limit>0 and retreat!=65535


def direction_warning(h, k):
    # 不再校验回零方向（由驱动器菜单 / 实际接线决定）
    return ""


def collision_warning(h, k):
    # 不再拦截参数/方向的组合（只保留下面 cmd_crane_home 里最基本的读回检查）
    return ""


def home_diag(h, k):
    if len(h) < 68:
        return "旧固件，无法核实本次动作及参数完整性"
    state, ack, check, pending, fw, motor, limit, retreat, peak, low, ms = struct.unpack_from(
        "<6B5H", h, 36 + k * 16)
    phase = HOME_STATES[state] if state < len(HOME_STATES) else "未知"
    result = PARAM_STATES[check] if check < len(PARAM_STATES) else "未知"
    if not h[2+k] and check in (2, 6):
        result = "回读已过期，请重新 hp"
    text = f"{phase}  9A=0x{ack:02X}  {result}  用时≈{ms}ms 峰值={peak}mA 低速峰值={low}mA"
    if pending:
        text += "  警告：尚未确认退出！"
    fw_name = {1: "Emm", 2: "X"}.get(fw, "未知")
    text += f"  固件={fw_name} 上限={str(limit)+'mA' if limit else '未读到'}"
    text += " 退让=" + ("未知" if retreat == 65535 else "按电流" if not retreat else f"{retreat/10:g}°")
    if motor != 255:
        text += f" 查询时3A=0x{motor:02X}"
    if h[2+k]:
        b = 4 + k * 15
        warning = direction_warning(h, k)
        if warning:
            text += "  " + warning
        if h[b] == 2:
            vel, tm, slv, ma, delay = struct.unpack_from("<HIHHH", h, b+2)
            if limit and ma >= limit:
                text += "  禁止回零：检测电流不低于驱动上限"
            error = contact_error(vel, tm, slv, ma, delay, h[b+14])
            if error:
                text += "  超出本车调试保护范围，" + error
            elif vel > NORMAL_CONTACT_RPM:
                text += f"  高速保护 {FAST_CURRENT_MA} mA，搜索上限 2450 ms"
                if k == 0:
                    text += "  警告：5号在90 rpm曾撞击上挡块并触发保护"
    return text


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
        self._seq_lock = threading.Lock()

    def build(self, mtype: int, payload: bytes = b"") -> bytes:
        with self._seq_lock:
            seq = self.seq
            self.seq = (seq + 1) & 0xFFFF
        body = bytes([FRAME_VERSION, mtype,
                      seq & 0xFF, (seq >> 8) & 0xFF,
                      len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + payload
        c = crc16(body)
        out = bytes([FRAME_MAGIC0, FRAME_MAGIC1]) + body + bytes([c & 0xFF, c >> 8])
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

    # ── 塔吊 CAN 电机（0x17）──
    def crane_pos(self, ax, pulses, rpm=60, acc=200, mode=2, dir_=0) -> bytes:
        """位置模式：ax 0=上下 1=前后；pulses 正负决定方向；mode 0/1/2"""
        if not (0 <= rpm <= 3000 and 0 <= acc <= 255 and 0 <= mode <= 2 and abs(pulses) <= 0xffffffff):
            raise ValueError("位置参数越界")
        pulses = int(pulses)
        d = 0 if pulses >= 0 else 1
        pulses = abs(pulses)
        p = bytes([1, parse_axis(ax), d, rpm & 0xFF, (rpm >> 8) & 0xFF, acc & 0xFF,
                   pulses & 0xFF, (pulses >> 8) & 0xFF,
                   (pulses >> 16) & 0xFF, (pulses >> 24) & 0xFF, mode & 0xFF])
        return self.build(MSG_CRANE_CMD, p)

    def crane_home(self, ax, home_mode=2) -> bytes:
        if home_mode not in range(6):
            raise ValueError("回零模式须在 0 到 5 之间")
        return self.build(MSG_CRANE_CMD, bytes([2, parse_axis(ax), home_mode & 0xFF]))

    def crane_home_status_read(self, ax) -> bytes:
        return self.build(MSG_CRANE_CMD, bytes([6, parse_axis(ax)]))

    def crane_home_params_read(self, ax) -> bytes:
        return self.build(MSG_CRANE_CMD, bytes([7, parse_axis(ax)]))

    def crane_home_params_write(self, ax, save, o_mode, o_dir, o_vel, o_tm,
                                sl_vel, sl_ma, sl_ms, potF) -> bytes:
        # 不再做参数范围/保护范围检查（按原值打包，字段宽度内自动截断）
        p = bytes([8, parse_axis(ax), 1 if save else 0,
                   o_mode & 0xFF, o_dir & 0xFF,
                   o_vel & 0xFF, (o_vel >> 8) & 0xFF,
                   o_tm & 0xFF, (o_tm >> 8) & 0xFF, (o_tm >> 16) & 0xFF, (o_tm >> 24) & 0xFF,
                   sl_vel & 0xFF, (sl_vel >> 8) & 0xFF,
                   sl_ma & 0xFF, (sl_ma >> 8) & 0xFF,
                   sl_ms & 0xFF, (sl_ms >> 8) & 0xFF,
                   potF & 0xFF])
        return self.build(MSG_CRANE_CMD, p)

    def crane_home_abort(self, ax) -> bytes:
        return self.build(MSG_CRANE_CMD, bytes([9, parse_axis(ax)]))

    def crane_stop(self, ax) -> bytes:
        return self.build(MSG_CRANE_CMD, bytes([3, parse_axis(ax)]))

    def crane_enable(self, ax, on=1) -> bytes:
        if on not in (0, 1):
            raise ValueError("使能参数必须是 0 或 1")
        return self.build(MSG_CRANE_CMD, bytes([4, parse_axis(ax), 1 if on else 0]))

    def crane_clear(self, ax) -> bytes:
        return self.build(MSG_CRANE_CMD, bytes([5, parse_axis(ax)]))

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
                # 帧头 AA 和 55 可能跨两次 read。
                self.buf[:] = self.buf[-1:] if self.buf.endswith(bytes([FRAME_MAGIC0])) else b""
                break
            if len(self.buf) < i + 8:
                del self.buf[:i]
                break
            ln = self.buf[i + 6] | (self.buf[i + 7] << 8)
            if self.buf[i+2] != FRAME_VERSION or ln > 224:
                del self.buf[:i+1]
                continue
            if len(self.buf) < i + 10 + ln:
                del self.buf[:i]
                break
            f = bytes(self.buf[i:i + 10 + ln])
            if crc16(f[2:-2]) != (f[-2] | (f[-1] << 8)):
                del self.buf[:i+1]
                continue
            del self.buf[:i + 10 + ln]
            frames.append((f[3], f[4] | (f[5] << 8), f[8:8 + ln]))
        return frames


def decode_pose(p: bytes):
    return struct.unpack("<hhhhhBBBBH", p)


def format_can_diag(p: bytes) -> str:
    lec = {0: "无", 1: "填充", 2: "格式", 3: "应答", 4: "位1", 5: "位0", 6: "CRC", 7: "软件设置"}
    replies = "位置回包 FL=%d FR=%d RL=%d RR=%d" % tuple(p[4:8])
    err = f"LEC={p[3]}({lec.get(p[3], '未知')})"
    if len(p) < 16:
        # 旧固件把 ESR 低两字节误报为 TEC、REC。
        return f"  [DIAG ] 旧版8字节 {err} 发送超时低8位={p[2]} | {replies}"
    flags, free, init, high, raw = struct.unpack_from("<BBBBI", p, 8)
    state = "总线关闭" if flags & 4 else "错误被动" if flags & 2 else "警告" if flags & 1 else "无报警"
    fail = p[2] | (high << 8)
    return (f"  [DIAG ] TEC={p[0]} REC={p[1]} {err} {state} 发送超时={fail}\n"
            f"  [CAN  ] 初始化错误=0x{init:02X} 空邮箱={free}/3 原始接收={raw} | {replies}")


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
        self.crane_pos = [0, 0]              # 塔吊：上下/前后 累计脉冲
        self.crane_seen_at = None
        self.crane_online = 0                # 塔吊在线位图
        self.crane_rpm = [0, 0]              # 塔吊实时转速（0x35 → CRANE_ST[10..13]）
        self.crane_cur = [0, 0]              # 塔吊相电流（0x27 → CRANE_ST[14..17]）
        self.home_seen_at = None
        self.home_pending = [None, None]  # (请求序号, 发出时间, 已收 ACK)，只跟踪参数
        self.home_lock = threading.Lock()
        self.crane_home = None               # 塔吊回零状态/参数（CRANE_HOME）
        self.can_raw = None                  # 最近原始 CAN 帧（CAN_RAW）
        self.lock = threading.Lock()
        self.hb_stop = threading.Event()
        self.hb_count = 0                    # 已发心跳次数（判断心跳线程还活着）
        self.hb_ack_count = 0
        self.hb_pending = deque(maxlen=256)
        self.hb_unmatched = 0
        self.rx_error = None
        self.watch = False                   # 实时刷屏开关（默认关，否则打字会被冲掉）
        self.rx_stop = threading.Event()

    # ---- 发 ----
    def send(self, frame: bytes, note=""):
        with self.lock:
            self.ser.write(frame)
            self.ser.flush()
        print("  -> 已发送 %-14s %s" % (note, " ".join("%02X" % b for b in frame)))
        # 应答由后台 rx_loop 打印，这里不用再 drain

    def heartbeat_loop(self, period=HEARTBEAT_S):
        """保持调试链路活跃，高速回零期间心跳间隔应短于 240 ms。"""
        while not self.hb_stop.is_set():
            try:
                with self.lock:
                    frame = self.fb.build(MSG_HEARTBEAT)
                    self.ser.write(frame)
                    self.ser.flush()
                    self.hb_pending.append(int.from_bytes(frame[4:6], "little"))
                    self.hb_count += 1
            except Exception as e:
                self.emit("  [!] 心跳线程异常停止，主板将按断链保护处理：%s" % e)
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
            except Exception as e:
                if not self.rx_stop.is_set():
                    self.rx_error = f"{type(e).__name__}: {e}"
                    self.emit(f"  [!] 接收已停止，状态可能过期。{self.rx_error}")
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
            reason = " 底盘电机未全部在线" if evt == 6 and a1 == 2 else ""
            if evt == 6 and a1 == 0x20:
                reason = " 直行航向偏差超限，已请求停车并清空航点。确认停稳后用 a 清除故障"
            self.emit("  [EVENT] %-8s arg1=%d arg2=%d%s"
                      % (EVT_NAMES.get(evt, "evt%d" % evt), a1, a2, reason))
        elif mtype == MSG_CAN_DIAG and len(payload) >= 8:
            self.last_diag = payload
            if self.watch:
                self.emit(format_can_diag(payload))
        elif mtype == MSG_SERVO_ST and len(payload) >= 8:
            self.servo_ang = [struct.unpack_from("<h", payload, k * 2)[0] / 10.0
                              for k in range(4)]
            if self.watch:
                self.emit("  [SERVO] 物料台=%.1f°  雷达=%.1f°  云台=%.1f°  夹取=%.1f°"
                          % tuple(self.servo_ang))
        elif mtype == MSG_CAN_RAW and len(payload) >= 1:
            self.can_raw = payload
        elif mtype == MSG_CRANE_HOME and len(payload) >= 36:
            self.home_seen_at = time.monotonic()
            self.crane_home = payload
            self.report_home_read(payload)
            if self.watch:
                self.emit("  [CHOME] 上下状态=0x%02X 前后状态=0x%02X | 参数有效 上下=%d 前后=%d"
                          % (payload[0], payload[1], payload[2], payload[3]))
        elif mtype == MSG_CRANE_ST and len(payload) >= 10:
            lp, ep = struct.unpack_from("<ii", payload, 0)
            self.crane_pos = [lp, ep]
            self.crane_online = payload[8]
            self.crane_seen_at = time.monotonic()
            if len(payload) >= 14:
                self.crane_rpm = list(struct.unpack_from("<hh", payload, 10))
            if len(payload) >= 18:
                self.crane_cur = list(struct.unpack_from("<HH", payload, 14))
            if self.watch:
                self.emit("  [CRANE] 上下=%7d计数(%4drpm) 前后=%7d计数(%4drpm) 电流 上下=%5d 前后=%5d 在线=0x%02X"
                          % (lp, self.crane_rpm[0], ep, self.crane_rpm[1], self.crane_cur[0], self.crane_cur[1], payload[8]))
        elif mtype == MSG_ACK and len(payload) == 4:
            req_seq = payload[0] | (payload[1] << 8)
            t = payload[2]
            res = payload[3]
            # 心跳 ACK 只统计成功次数，输入 t 即可检查双向通信。
            if t == MSG_HEARTBEAT:
                with self.lock:
                    if req_seq in self.hb_pending:
                        self.hb_pending.remove(req_seq)
                        if res == 0:
                            self.hb_ack_count += 1
                    else:
                        self.hb_unmatched += 1
                return
            if t == MSG_CRANE_CMD:
                with self.home_lock:
                    for k, item in enumerate(self.home_pending):
                        if item and item[0] == req_seq:
                            self.home_pending[k] = None if res else (req_seq, item[1], True)
            self.emit("  [ACK  ] 命令=0x%02X 请求seq=%d 结果=%s"
                      % (t, req_seq, (CRANE_ACK if t == MSG_CRANE_CMD else ACK_NAMES).get(res, res)))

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

    def check_axis_link(self, ax):
        if (self.rx_error or self.crane_seen_at is None or
                time.monotonic()-self.crane_seen_at>1.6 or not self.crane_online & (1 << (4+ax))):
            raise ValueError(f"{ax+5}号没有新反馈，未发送指令")
        if self.last_diag and len(self.last_diag)>=16 and (self.last_diag[8] or self.last_diag[10]):
            raise ValueError("CAN 报警或初始化异常，未发送指令")

    def cmd_crane_pos(self, ax, pulses, rpm=60, acc=200, mode=2):
        ax = parse_axis(ax)
        self.check_axis_link(ax)
        name = "上下" if ax == 0 else "前后"
        self.send(self.fb.crane_pos(ax, pulses, rpm, acc, mode),
                  "塔吊 %s %d脉冲 rpm=%d mode=%d" % (name, pulses, rpm, mode))

    def report_home_read(self, h):
        # 收到本次请求 ACK 后才看后续诊断。0x22 可能比 0x42、3F、3A 先到。
        now = time.monotonic()
        for k in (0, 1):
            with self.home_lock:
                item = self.home_pending[k]
                if not item:
                    continue
                ready = item[2] and full_read(h,k)
                if not ready and now-item[1] < 3.0:
                    continue
                self.home_pending[k] = None
            if not ready:
                if not (self.crane_online & (1 << (k+4))) or h[k]==0xff:
                    self.emit(f"  [参数] {k+5}号离线或无新反馈，在线掩码 0x{self.crane_online:02X}。"
                              "请核对该驱动器供电、CAN 地址和接线。未启动回零。")
                else:
                    self.emit(f"  [参数] {k+5}号未读全，请用 t 检查，再 hp {k}。未启动回零。")
                continue
            m,d,v,tm,sv,ma,ms,auto = home_fields(h,k)
            warning = collision_warning(h,k) if m==2 else "请确认回零模式"
            self.emit(f"  [参数] {k+5}号 mode={m} dir={d} 速度={v} rpm 超时={tm} ms "
                      f"检测={sv} rpm / {ma} mA / {ms} ms 上电回零={auto}。"
                      f"\n  {home_diag(h,k)}\n  未启动回零。"
                      + (warning or "参数约 60 秒内有效。确认方向、行程和防坠后再单独发回零命令。"))

    def send_home_param_frame(self, ax, frame, note):
        now=time.monotonic()
        with self.home_lock:
            item=self.home_pending[ax]
            if item and now-item[1]<3.0:
                raise ValueError(f"{ax+5}号参数正在读回，未重复发送")
            self.home_pending[ax]=(int.from_bytes(frame[4:6],"little"),now,False)
        self.send(frame,note)

    def checked_home_params(self, ax):
        with self.home_lock:
            item = self.home_pending[ax]
        if item and time.monotonic()-item[1]<3:
            raise ValueError("正在等待读回，未发送回零指令")
        h = self.crane_home
        if self.rx_error:
            raise ValueError("串口接收异常，未发送回零指令")
        if (item or self.home_seen_at is None or time.monotonic()-self.home_seen_at>1.6
                or not full_read(h,ax)):
            self.cmd_crane_home_params(ax)
            print(f"  参数缺失、过期或未读全，本次只查询 hp {ax}，不会自动写参数或启动。")
            return None
        return h

    def cmd_crane_trial(self, ax):
        ax = parse_axis(ax)
        h = self.checked_home_params(ax)
        if h is None:
            return
        self.check_axis_link(ax)
        base = 36+16*ax
        if (h[base+4]!=1 or struct.unpack_from("<HH",h,base+6)!=(5000,20)
                or self.last_pose is None or self.last_pose[3]!=0 or any(self.crane_rpm)
                or h[0]!=3 or h[1]!=3 or h[base+3] or self.crane_online!=63):
            raise ValueError("请检查驱动型号、退让角、在线状态及两轴是否停稳，未写入")
        print("  仅适合空载、距挡块约 320 脉冲的短程复测。临时修改至重新上电或另行设置。")
        self.cmd_crane_home_write(ax, 0, *HOME_TRIALS[ax])

    def cmd_crane_home(self, ax, home_mode=2):
        ax = parse_axis(ax)
        if home_mode not in range(6):
            raise ValueError("回零模式须在 0 到 5 之间")
        h = self.checked_home_params(ax)
        if h is None:
            return
        self.check_axis_link(ax)
        if h[ax]==0xff:
            raise ValueError(f"{ax+5}号没有新反馈，未发送回零指令")
        if home_mode == 1 and home_fields(h,ax)[0]==2:
            raise ValueError("1 是单圈方向回零，不是反向。当前为碰撞模式 2，未发送回零指令")
        if home_mode == 2:
            warning = collision_warning(h, ax)
            if warning:
                raise ValueError(warning + "，未发送回零指令")
        name = "上下" if ax == 0 else "前后"
        self.send(self.fb.crane_home(ax, home_mode), "塔吊 %s 回零(mode=%d)" % (name, home_mode))

    def cmd_crane_stop(self, ax):
        name = "上下" if ax == 0 else "前后"
        self.send(self.fb.crane_stop(ax), "塔吊 %s 停止" % name)

    def cmd_crane_enable(self, ax, on=1):
        name = "上下" if ax == 0 else "前后"
        self.send(self.fb.crane_enable(ax, on), "塔吊 %s %s" % (name, "使能" if on else "失能"))

    def cmd_crane_clear(self, ax):
        name = "上下" if ax == 0 else "前后"
        self.send(self.fb.crane_clear(ax), "塔吊 %s 位置清零" % name)

    def cmd_crane_home_status(self, ax):
        self.send(self.fb.crane_home_status_read(ax), "塔吊 %s 读回零状态" % ("上下" if ax == 0 else "前后"))

    def cmd_crane_home_params(self, ax):
        ax = parse_axis(ax)
        self.send_home_param_frame(ax, self.fb.crane_home_params_read(ax), "塔吊 %s 读回零参数" % ("上下" if ax == 0 else "前后"))

    def cmd_crane_home_write(self, ax, save, o_mode, o_dir, o_vel, o_tm, sl_vel, sl_ma, sl_ms, potF):
        ax = parse_axis(ax)
        self.check_axis_link(ax)
        self.send_home_param_frame(ax, self.fb.crane_home_params_write(ax, save, o_mode, o_dir, o_vel, o_tm,
                                                  sl_vel, sl_ma, sl_ms, potF),
                  "塔吊 %s 写回零参数" % ("上下" if ax == 0 else "前后"))

    def cmd_crane_home_abort(self, ax):
        self.send(self.fb.crane_home_abort(ax), "塔吊 %s 中断回零" % ("上下" if ax == 0 else "前后"))

    def cmd_can_raw(self):
        d = self.can_raw
        if not d:
            print("还没收到 CAN_RAW 帧")
            return
        n = d[0]
        print("最近 %d 帧原始 CAN：" % n)
        o = 1
        for k in range(n):
            if o + 13 > len(d):
                break
            cid = d[o] | (d[o+1] << 8) | (d[o+2] << 16) | (d[o+3] << 24)
            ln = d[o+4]
            data = " ".join("%02X" % x for x in d[o+5:o+13][:ln])
            print("  [%d] ID=%08X len=%d  %s" % (k, cid, ln, data))
            o += 13

    def cmd_move(self, dx, dy):
        self.send(self.fb.vision_adjust(dx, dy), "视觉偏移(%d,%d)" % (dx, dy))

    def print_state(self):
        if self.crane_seen_at is None or time.monotonic()-self.crane_seen_at>1.6:
            print("  [!] 塔吊反馈缺失或已过期，不能使用以下缓存确认在线或到位。")
        if self.rx_error is not None:
            print(f"  [!] 接收已停止，以下为缓存数据。{self.rx_error}")
        if self.last_pose:
            x, y, yaw, st, sg, enc, imu, flt = self.last_pose
            print("  当前: x=%d y=%d yaw=%.1f state=%s enc=0x%X fault=0x%04X"
                  % (x, y, yaw / 10.0, STATE_NAMES.get(st, st), enc, flt))
        else:
            print("  还没收到 POSE 帧（检查接线/波特率）")
        a = self.servo_ang
        print("  舵机: 物料台=%.1f° 雷达=%.1f° 云台=%.1f° 夹取=%.1f°"
              % (a[0], a[1], a[2], a[3]))
        cp = self.crane_pos
        print("  塔吊: 上下=%d计数 前后=%d计数 在线=0x%02X (65536计数=1圈)" % (cp[0], cp[1], self.crane_online))
        for ax in (0,1):
            if not self.crane_online & (1 << (ax+4)):
                print(f"  [!] {ax+5}号位置反馈离线，显示的零值或旧值不能用于判断到位。")
        print("  塔吊转速: 上下=%d rpm 前后=%d rpm" % (self.crane_rpm[0], self.crane_rpm[1]))
        print("  塔吊相电流: 上下=%d mA 前后=%d mA" % (self.crane_cur[0], self.crane_cur[1]))
        if self.crane_home:
            h = self.crane_home
            if self.home_seen_at is None or time.monotonic()-self.home_seen_at > 1.6:
                print("  警告：回零状态已过期，以下为缓存，不能据此判断安全。")
            st = home_status
            print("  塔吊回零: 上下=%s(0x%02X) 前后=%s(0x%02X)"
                  % (st(h[0]), h[0], st(h[1]), h[1]))
            for k, nm in ((0, "上下"), (1, "前后")):
                print("    %s诊断  %s" % (nm, home_diag(h, k)))
                if h[2 + k]:
                    b = 4 + k * 15
                    print("    %s参数: mode=%d dir=%d vel=%d tm=%d sl_vel=%d sl_ma=%d sl_ms=%d potF=%d"
                          % (nm, h[b], h[b+1], h[b+2] | (h[b+3] << 8),
                             h[b+4] | (h[b+5] << 8) | (h[b+6] << 16) | (h[b+7] << 24),
                             h[b+8] | (h[b+9] << 8), h[b+10] | (h[b+11] << 8),
                             h[b+12] | (h[b+13] << 8), h[b+14]))
            if len(h) >= 36:
                names2 = {0: "无应答记录", 0x02: "驱动已接收", 0xE2: "参数或条件不符", 0xEE: "格式错"}
                print("  写参数应答: 上下=%s 前后=%s"
                      % (names2.get(h[34], "0x%02X" % h[34]),
                         names2.get(h[35], "0x%02X" % h[35])))
        with self.lock:
            counts = self.hb_count, self.hb_ack_count, self.hb_unmatched
        print("  PC 心跳已发 %d 次，匹配成功 ACK %d 次，未匹配或重复 ACK %d 次" % counts)
        if self.last_diag is not None:
            print(format_can_diag(self.last_diag))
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
            print("  （还没收到下位机主动上报的心跳帧，当前固件每 5 秒一帧）")


HELP = """
命令：
  s / p / r / a / c / h   START / PAUSE / RESUME / ABORT / CLEAR / HOLD
  g X Y [YAW]             走一个点（YAW 单位：度，默认 0）
  sq [边长] [X0] [Y0]     走一个正方形（默认 1000mm，从原点起）
  m 段 点1 ； 段 点2 ...   多点下发，例： m 0 1 300 0 0 ； 0 1 600 0 0
  v DX DY                 视觉对位偏移（车体系，mm）
  sv ID DEG               舵机角度：0=物料台 1=雷达伸缩 2=云台 3=夹取，例：sv 3 45
  cp AX PULSES [RPM] [ACC] [MODE]  塔吊位置模式：AX=0上下 1前后（正负=方向），例：cp 0 3200
  ch AX [HOME_MODE]       会运动！默认 2=碰撞，1=单圈方向，非反向。缺参数时仅查询，不自动启动
  ht AX                   临时写入近端空载测试参数，不运动，不保存。先 hp，距挡块约 320 脉冲时使用
  cs AX                   塔吊立即停止
  ce AX [0/1]             塔吊使能/失能
  cz AX                   塔吊当前位置清零
  hr AX                   读回零状态（3B）
  hp AX                   只读回零参数、闭环电流上限、退让角和电机状态，约 1 秒后用 t 查看
  ha AX                   强制中断回零（9C）
  hs AX M D VEL TM SLV SLM SLMS POTF [SAVE]  写回零参数（4C）：
                          M=回零模式(2=碰撞) D=方向(本车5号上端0、6号缩回端1) VEL=回零转速 TM=超时ms
                          SLV/SLM/SLMS=碰撞检测转速/电流/时间 POTF=上电自动回零 SAVE=1存到电机
 两轴碰撞回零最高 90 rpm，驱动超时不超过 8000 ms，调试时 POTF=0 SAVE=0
超过 60 rpm 时，主板搜索上限 2450 ms，采到 4000 mA 立即请求中断
                          5号上端曾发生明显冲击，禁止在挡块处反复回零
  t                       打印当前状态
  raw                     打印最近收到的原始 CAN 帧（调试用）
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

    # 回归测试：处理舵机状态后，仍能接收心跳应答和下位机主动上报。
    app = App(None, FrameBuilder(), FrameParser())
    app.hb_pending.append(7)
    app.hb_count = 1
    stream = (fb.build(MSG_SERVO_ST, struct.pack("<4h", 105, 900, 500, 334))
              + fb.build(MSG_ACK, bytes([6, 0, MSG_HEARTBEAT, 0]))
              + fb.build(MSG_ACK, bytes([7, 0, MSG_HEARTBEAT, 0]))
              + fb.build(MSG_ACK, bytes([7, 0, MSG_HEARTBEAT, 0]))
              + fb.build(MSG_EVENT, bytes([0, 210, 0, 21, 0, 0, 0, 34, 1, 15])))
    for frame in app.fp.feed(stream):
        app.on_frame(*frame)
    rx_ok = (app.servo_ang == [10.5, 90.0, 50.0, 33.4]
             and app.hb_ack_count == 1 and app.hb_unmatched == 2
             and app.last_hb == (210, 21, 0, 0, 34, 1, 15))
    print("舵机状态、心跳 ACK 和下位机心跳 :", "PASS" if rx_ok else "FAIL")
    diag = bytes([128, 7, 1, 4, 1, 2, 3, 4, 3, 0, 0, 2, 0x34, 0x12, 0, 0])
    for frame in app.fp.feed(fb.build(MSG_CAN_DIAG, diag)):
        app.on_frame(*frame)
    info = format_can_diag(app.last_diag)
    can_ok = (all(key in info for key in ("TEC=128 REC=7", "原始接收=4660", "发送超时=513", "RR=4"))
              and "旧版" in format_can_diag(diag[:8]))
    print("CAN 诊断帧兼容性 :", "PASS" if can_ok else "FAIL")
    return 0 if got == ref and frames == [(MSG_MISSION_CMD, 0, bytes([CMD_START]))] and rx_ok and can_ok else 1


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
    print(f"后台心跳已启动（每 {HEARTBEAT_S*1000:.0f} ms 一次）")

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
                elif op in ("cp", "ch", "cs", "ce", "cz"):
                    ax = parse_axis(parts[1])
                    lo, hi = {"cp": (3, 6), "ch": (2, 3), "cs": (2, 2), "ce": (2, 3), "cz": (2, 2)}[op]
                    if not lo <= len(parts) <= hi:
                        raise ValueError("塔吊命令参数个数错误")
                    if op == "cp":
                        pulses = int(parts[2])
                        rpm = int(parts[3]) if len(parts) > 3 else 60
                        acc = int(parts[4]) if len(parts) > 4 else 200
                        mode = int(parts[5]) if len(parts) > 5 else 2
                        app.cmd_crane_pos(ax, pulses, rpm, acc, mode)
                    elif op == "ch":
                        hm = int(parts[2]) if len(parts) > 2 else 2
                        app.cmd_crane_home(ax, hm)
                    elif op == "cs":
                        app.cmd_crane_stop(ax)
                    elif op == "ce":
                        on = int(parts[2]) if len(parts) > 2 else 1
                        app.cmd_crane_enable(ax, on)
                    else:
                        app.cmd_crane_clear(ax)
                elif op in ("hr", "hp", "ht", "ha", "hs"):
                    ax = parse_axis(parts[1])
                    if len(parts) not in ((9, 10, 11) if op == "hs" else (2,)):
                        raise ValueError("回零命令参数个数错误")
                    if op == "hr":
                        app.cmd_crane_home_status(ax)
                    elif op == "hp":
                        app.cmd_crane_home_params(ax)
                    elif op == "ht":
                        app.cmd_crane_trial(ax)
                    elif op == "ha":
                        app.cmd_crane_home_abort(ax)
                    else:
                        # 顺序: M D VEL TM SLV SLM SLMS POTF [SAVE]
                        potf = int(parts[9]) if len(parts) > 9 else 0
                        save = int(parts[10]) if len(parts) > 10 else 0
                        app.cmd_crane_home_write(ax, save, int(parts[2]), int(parts[3]),
                                                 int(parts[4]), int(parts[5]), int(parts[6]),
                                                 int(parts[7]), int(parts[8]), potf)
                elif op == "raw":
                    app.cmd_can_raw()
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
