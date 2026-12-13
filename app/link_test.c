/**
 * @file    link_test.c
 * @brief   USART1 通信最小闭环：收帧 → 校验 → 回 ACK + 500ms 心跳
 *
 * ── 一次完整的交互长这样 ──────────────────────────────────────────────
 *
 *   上位机                          下位机（本文件）
 *   ──────                          ────────────────
 *   发 AA 55 01 14 00 00 00 00 EC C6
 *        │
 *        └── 字节流 ──▶ Uart1 缓冲 ──▶ Frame_Feed 逐字节拆
 *                                        │ CRC 通过
 *                                        ▼
 *                                   on_frame(type=0x14)
 *                                        │
 *   收 AA 55 01 82 xx xx 04 00 ss ss 14 00 yy yy
 *        ◀── send_frame(MSG_ACK, {seq, 0x14, 0x00}) ┘
 *
 *
 * ── 心跳的两层含义 ────────────────────────────────────────────────────
 *   车 → Pi：每 500ms 发 EVENT(evt=0)，证明"车还活着"
 *   Pi → 车：Pi 也要发，否则车会认为链路断了（断链策略：300ms 告警 / 1500ms 停车）
 *   只做单向是常见错误。
 */
#include "link_test.h"
#include "uart1.h"
#include "frame.h"
#include "nav.h"          /* NavPoint_t / Nav_PushStage / Nav_Count */
#include "main.h"          /* HAL_GetTick()：毫秒计数 */
#include <string.h>        /* memcpy */
#include "cmsis_os.h"
#include "bsp_can.h"
#include "emm_v5_wrap.h"
#include "odom.h"
#include "imu.h"         /* 陀螺仪：只服务底盘，不参与上下位机协议 */
#include "chassis.h"     /* 底盘运动控制：航点 → 四轮转速 */
#include "screen.h"
#include "servo.h"       /* 塔吊：物料盘旋转 + 夹爪开合（两路 50Hz 舵机） */

/* ★临时排查开关（v40）：
 *   1 = 正常启用舵机（Servo_Init / Servo_Step 都会跑）
 *   0 = 完全不用舵机代码（连 Init 都不调）→ 用来对比"是不是舵机代码导致的"
 *   查完把这里恢复成 1。 */
#define SERVO_ENABLE   1U

/* 心跳周期。正式值 500ms：配合断链阈值，连丢 3 个心跳（1.5s）才判断开。
 * 太快浪费带宽，太慢则上位机要很久才发现车已经死了。
 * ★调试期临时放大到 4000，方便在串口助手里看清 ACK；比赛前必须改回 500。 */
#define HB_MS 5000U

/* 发送序号：每发一帧 +1，用来配对和排查丢帧。
 * 16 位，回绕一次要 65536 帧，比赛期间不会回绕。 */
static uint16_t s_seq;

/* 上一次发心跳的时刻（毫秒） */
static uint32_t s_last_hb;
static uint32_t s_last_diag;               /* 上次发 CAN 诊断帧的时刻 */

/*0x13 变量*/
typedef enum {
    MISSION_IDLE = 0, /* 空闲\未启动 */
    MISSION_RUN = 1, /* 启动 */
    MISSION_HOLD = 2, /* 暂停 */
    MISSION_DONE = 3, /* 完成 */
    MISSION_FAULT = 4 /* 故障 */
}mission_state_t;

static mission_state_t s_mission = MISSION_IDLE; /* 当前任务状态 */

/*0x11 变量*/
static uint16_t s_last_stage = 0xFFFFU; /* 还没有收到过0x11 */
static uint8_t  s_last_wp    = 0U;

/* 当前执行的段号：收到 0x11 时更新，将来 STAGE_DONE 时 +1 */
static uint8_t  s_cur_stage;

/* 故障码，位定义见 frame.h 的 FAULT_xxx */
static uint16_t s_fault;

/* 任务码（0x10 收到的那 20 字节文本），只用于上屏显示，不参与逻辑。
 * 多留 4 字节给结尾 '\0'，防止上位机发满 20 字节时越界。 */
static char s_task_code[24];

/* ── 断链检测 ──
 * 只在上位机“应该一直在”的时候检查（也就是车真的在跑的时候），
 * 停在台架上调试时几秒不发命令是很正常的，不能因此报故障。
 * 阈值：> 300ms 告警（TODO：等有屏幕后闪灯），> 1500ms 直接停车并置故障。 */
static uint32_t s_last_pi_ms;    /* 最近一次收到上位机任何帧的时刻 */

/* ★诊断：本次启动的复位原因（位含义见 LinkTest_Init 里的注释） */
static uint8_t  s_rst_cause;
/* ── 停稳（STABLE）上报 ──
 * Pi 收到 STABLE 才做 AMCL 纠偏，所以这个事件必须由“车确实停了”触发。
 * 现在底盘还没做，先用 s_need_stable 手动置位（暂停时会置），
 * 等 chassis.c 做好，把这段的判定换成 Chassis_IsStill() 即可。 */
static uint8_t  s_need_stable;   /* 1 = 需要报一次停稳 */
static uint8_t  s_stable_sent;   /* 1 = 这一轮已经报过了 */
static uint8_t  s_still_armed;   /* 1 = 停稳计时已经起跑 */
static uint32_t s_still_since;   /* 开始静止的时刻 */

/* 调试开关：验收 ACK/队列时先关掉 POSE，免得 20Hz 刷屏看不见别的帧 */
#define POSE_ENABLE   1
static uint32_t s_last_pose_ms;
static uint32_t s_pose_cnt;          /* 累计发了几帧，调试用 */

/* 前向声明：send_frame 定义在文件下方，send_pose 要先用到它 */
static void send_frame(uint8_t type, const uint8_t *pl, uint16_t len);

//  #if (SQUARE_TEST == 0U)
//  /* ★临时测试：上电后直接给电机转速，验证 CAN（测完删掉） */
//   static uint8_t  s_motor_test_done;   /* 0=还没发，1=已发过 */
//   static uint32_t s_motor_test_t0;     /* 上电时刻 */
//  #endif

/* 0x80位姿上报,20Hz */
#if (POSE_ENABLE != 0)
static void send_pose(void)
{
    frame_pose_t p;
    /* 里程计的更新在 LinkTest_Step() 里每 20ms 做一次
     * （底盘控制也要用最新位姿，不能等 POSE 被打开才更新）。
     * 这里只读，不再更新。 */
    /* ── 假数据 ──
     * 等 CAN 和陀螺仪接上，把下面几行换成真实值：
     *   p.x_mm / p.y_mm / p.yaw_ddeg  ← 里程计 + 陀螺仪
     *   p.vx_mmps / p.vy_mmps         ← 底盘
     *   p.enc_mask / p.imu_ok         ← 在线状态
     */
    p.x_mm      = Odom_X();
    p.y_mm      = Odom_Y();
    p.yaw_ddeg  = (int16_t)(Odom_YawDeg() * 10.0f);
    /* ★必须用 int16_t，不能写 uint16_t！
     *   (uint16_t)(-1789.0f) 是"负数转无符号"，在 ARM 上属于未定义行为，
     *   实测结果直接是 0 —— 表现为 yaw 只要是负角度就变成 0.0，
     *   所以转过 180° 后会看到"yaw 突然归零"的假象（其实陀螺仪一直是对的）。
     *   yaw_ddeg 本身是 int16_t 字段，用 int16_t 转型才能保住负号。 */
    /* ★临时诊断：vx = 左前轮实际下发转速，vy = IMU 自己算的 yaw（和上面 yaw 对照） */
    /* ★★ 当前临时改成"串口收包诊断"（查 PC→MCU 为什么不通）：
     *      raw  字段 = USART1 收到的字节总数（16 位）
     *      iyaw 字段 = 校验通过的好帧数（乘 10 显示，工具会除以 10 还原）
     *   判读：
     *      加 `s` 前后 raw 不涨   → PC→MCU 这根线断 / 没接 / 接反
     *      raw 涨但 ok 不涨       → 收到字节但帧全错（波特率/CRC/线路干扰）
     *      raw 和 ok 都涨         → 接收正常，问题在 MCU 的处理逻辑
     *   查完改回： vx = Chassis_LastRpm(0); vy = Imu_YawDeg()*10; */
    p.vx_mmps   = Chassis_LastRpm(0U);              /* 左前轮转速 */
    p.vy_mmps   = (int16_t)(Imu_YawDeg() * 10.0f);  /* IMU 自己的 yaw（0.1°） */
    p.state     = (uint8_t)s_mission;   /* ← 接第 1 步做的状态机 */
    p.stage     = s_cur_stage;          /* ← 当前第几段（收到 0x11 时更新） */
    p.enc_mask  = Emm_OnlineMask();                /* 还没有编码器 */
    /* ★临时诊断：优先用 Imu_DebugState()，它能区分
     *   0 = 一个字节都没收到（接线/插座 UART 不对）
     *   1 = 正常
     *   2 = 收到字节但帧校验全错（波特率不对）
     * 调好之后改成：p.imu_ok = Imu_Ok() ? 1U : 0U; */
    p.imu_ok    = Imu_DebugState();
    /* ★临时：高字节打上固件标记 0xB1，用来确认新固件到底有没有烧进去。
     *   v1 = 0xB0（角度帧用 #if 关掉）
     *   v2 = 0xB1（角度帧代码彻底删掉，纯积分）← 现在这版
     *   烧录确认无误后，把这行改回： p.fault = s_fault; */
    p.fault     = (uint16_t)(0xD900U | s_fault);

    send_frame(MSG_POSE, (const uint8_t *)&p, (uint16_t)sizeof(p));
    s_pose_cnt++;
}
#endif  /* POSE_ENABLE */

/**
 * 处理 0x11 段任务表（解析段任务，把航点入队）
 * @return 0 成功 / 1 队列满 / 2 载荷不对
 */
static uint8_t handle_stage_plan(const uint8_t *pl, uint16_t len)
{
    frame_stage_hdr_t h;
    NavPoint_t pts[8];                 /* 单段最多 8 个点，够用 */
    uint16_t n;
    uint16_t i;

    if ((pl == 0) || (len < sizeof(frame_stage_hdr_t))) {
        return 2U;                     /* 长度至少要有 12 字节头 */
    }
    memcpy(&h, pl, sizeof(h));         /* ★用 memcpy，不要强转指针 */

    if (h.stage >= NAV_MAX_STAGE)  return 2U;
    if (h.wp_count > 8U)           return 2U;

    /* ★先确认"头之后正好是整数个航点"。
     * 少了这一步：如果 len = 12 + 8n + 3（尾巴带垃圾），
     * 下面的除法会向下取整成 n，而它可能恰好等于 wp_count，
     * 于是“带垃圾尾巴的帧”也会被当成合法帧接受。 */
    if (((len - sizeof(frame_stage_hdr_t)) % sizeof(frame_wp_t)) != 0U) {
        return 2U;
    }

    /* 实际航点数 = (总长 - 头) / 每个航点大小；必须和头里声明的 wp_count 一致 */
    n = (uint16_t)((len - sizeof(h)) / sizeof(frame_wp_t));
    if (n != (uint16_t)h.wp_count) return 2U;

    /* 逐个把航点拷出来、转 float、填进 pts[]*/
    for (i = 0U; i < n; i++) {
        frame_wp_t w;
        memcpy(&w, pl + sizeof(h) + i * sizeof(frame_wp_t), sizeof(w));
        pts[i].x_mm    = (float)w.x_mm;
        pts[i].y_mm    = (float)w.y_mm;
        pts[i].yaw_deg = (float)w.yaw_ddeg / 10.0f;
        pts[i].stage   = h.stage;
        pts[i].flags   = w.flags;
    }

    /* ★用 Nav_ReplaceStage 而不是 Nav_PushStage：上位机重发同一段时，
     * 先把该段旧点摘掉再加新点，否则会重复入队、车会重复跑。 */
    if (Nav_ReplaceStage(h.stage, pts, (uint8_t)n) != 0U) {
        return 1U;                     /* 队列满 */
    }

    s_last_stage  = h.stage;
    s_last_wp     = (uint8_t)n;
    s_cur_stage   = h.stage;
    s_need_stable = 0U;      /* 来了新航点，车马上要走，不再需要报“停稳” */
    return 0U;
}

/**
 * 处理 0x12 航点补丁（追加 / 替换当前段剩余）
 * @return 0 成功 / 1 队列满 / 2 载荷不对 / 3 未知 mode
 */
static uint8_t handle_waypoint_patch(const uint8_t *pl, uint16_t len)
{
    frame_patch_hdr_t h;
    NavPoint_t pts[8];
    uint16_t   n;
    uint16_t   i;

    if ((pl == 0) || (len < sizeof(frame_patch_hdr_t))) {
        return 2U;
    }
    memcpy(&h, pl, sizeof(h));

    if (h.stage >= NAV_MAX_STAGE) return 2U;
    if (h.wp_count > 8U)          return 2U;

    /* 和 0x11 一样：头之后必须是整数个航点 */
    if (((len - sizeof(frame_patch_hdr_t)) % sizeof(frame_wp_t)) != 0U) {
        return 2U;
    }
    n = (uint16_t)((len - sizeof(h)) / sizeof(frame_wp_t));
    if (n != (uint16_t)h.wp_count) return 2U;

    for (i = 0U; i < n; i++) {
        frame_wp_t w;
        memcpy(&w, pl + sizeof(h) + i * sizeof(frame_wp_t), sizeof(w));
        pts[i].x_mm    = (float)w.x_mm;
        pts[i].y_mm    = (float)w.y_mm;
        pts[i].yaw_deg = (float)w.yaw_ddeg / 10.0f;
        pts[i].stage   = h.stage;
        pts[i].flags   = w.flags;
    }

    if (h.mode == WP_MODE_REPLACE) {
        /* 替换：AMCL 纠偏后重规划，把这一段的剩余点整体换掉 */
        if (Nav_ReplaceStage(h.stage, pts, (uint8_t)n) != 0U) return 1U;
    } else if (h.mode == WP_MODE_APPEND) {
        /* 追加：绕障，在队尾补点，原有进度不动 */
        if ((n > 0U) && (Nav_PushStage(h.stage, pts, (uint8_t)n) != 0U)) return 1U;
    } else {
        return 3U;                      /* 未知 mode */
    }

    s_cur_stage   = h.stage;
    s_need_stable = 0U;
    return 0U;
}

/**
 * 处理 0x15 视觉对位偏移
 * @return 0 成功 / 2 载荷不对
 *
 * 车体系偏移 (dx 右 / dy 前)，单位 mm。
 * 直接交给底盘：Chassis_MoveBy() 只设定目标，不阻塞；
 * 真正走到位后 chassis.c 会通过回调发 EVT_VISION_DONE。
 */
static uint8_t handle_vision_adjust(const uint8_t *pl, uint16_t len)
{
    frame_vision_t v;

    if ((pl == 0) || (len < sizeof(frame_vision_t))) {
        return 2U;
    }
    memcpy(&v, pl, sizeof(v));

    /* 简单校验：偏移量不该是天文数字（±32000mm 超出场地范围，说明帧错位） */
    if ((v.dx_mm > 32000) || (v.dx_mm < -32000)) return 2U;
    if ((v.dy_mm > 32000) || (v.dy_mm < -32000)) return 2U;

    /* 目标丢失（flags bit1）：不动，交给视觉下次重发 */
    if ((v.flags & 0x02U) == 0U) {
        Chassis_MoveBy(v.dx_mm, v.dy_mm);   /* 不阻塞，走下去后自动报 VISION_DONE */
    }

    return 0U;
}

/**
 * 处理 0x13 任务命令（开始/暂停/继续/中止/清空）
 * @return 0 成功；2 载荷不对；3 未知命令   ← 这个值会写进 ACK 的 result 字节
 */
static uint8_t handle_mission_cmd(const uint8_t *pl, uint16_t len)
{
    if ((pl == 0) || (len < 1U)) {
        return 2U;                        /* 命令字都没带 */
    }

    switch (pl[0]) {
    case 1U:                              /* START：开始新一轮 */
        if (s_mission != MISSION_IDLE) {
            return 1U;                    /* 已经在跑/暂停/故障：拒绝重复启动 */
        }
        Nav_Clear();                      /* ★必须清：上一轮的残留航点不清掉，
                                           *   第二轮会从"上一轮剩下的点"开始走 */

        /* ★把"现在"定义成新原点：
         *   否则上一轮停在 (616,0)，这一轮目标 (600,0) 就在身后 16mm，
         *   车几乎不动却报"到位"——表现就是"有时候很准、有时候差很多"。
         *   清零后每轮都从 (0,0,0°) 出发，重复性才有可比性。 */
        Odom_Init();
        Imu_ResetYaw();

        s_cur_stage   = 0U;
        s_fault       = 0U;
        s_need_stable = 0U;
        s_mission     = MISSION_RUN;
        return 0U;

    case 2U:                              /* PAUSE：暂停 */
        if (s_mission != MISSION_RUN) {
            return 1U;                    /* 没在跑，谈何暂停 */
        }
        s_mission     = MISSION_HOLD;
        s_need_stable = 1U;               /* 停下后要主动告诉 Pi“我停稳了” */
        s_stable_sent = 0U;
        s_still_armed = 0U;
        return 0U;

    case 3U:                              /* RESUME：从暂停处继续，什么都不清 */
        if (s_mission != MISSION_HOLD) {
            return 1U;                    /* 没在暂停，谈何继续 */
        }
        s_mission     = MISSION_RUN;
        s_need_stable = 0U;
        return 0U;

    case 4U:                              /* ABORT：中止 */
    case 5U:                              /* CLEAR：清空 */
        s_mission     = MISSION_IDLE;
        s_fault       = 0U;
        s_need_stable = 0U;
        Nav_Clear();
        return 0U;

    case 6U:                              /* HOLD：原地别动（AMCL 算不出位姿时用） */
        s_mission     = MISSION_HOLD;
        s_need_stable = 1U;
        s_stable_sent = 0U;
        s_still_armed = 0U;
        return 0U;

    default:
        return 3U;                        /* 未知命令：状态不动 */
    }
}

/**
 * 组帧并发送一条命令。
 * 注意：这个函数是"发一帧"，不负责重发，也不等对方 ACK。
 */
static void send_frame(uint8_t type, const uint8_t *pl, uint16_t len)
{
    /* 栈上开缓冲：最大帧 = 8 头 + 224 载荷 + 2 CRC = 234 字节。
     * 任务栈有 4KB，放这个是安全的。 */
    uint8_t  buf[FRAME_HDR_LEN + FRAME_MAX_PAYLOAD + 2U];

    /* Frame_Encode 会填好所有字段并算 CRC，返回总长度 */
    uint16_t n = Frame_Encode(type, pl, len, s_seq, buf);

    if (n > 0U) {
        Uart1_Write(buf, (int)n);   /* 阻塞发送，约 0.7ms（14 字节） */
        s_seq++;                    /* 序号只在真正发出去后才递增 */
    }
}

/**
 * @brief 底盘事件回调：chassis.c 里发生"到位/段完成/对位完成/故障"时调过来
 * @note  为什么用回调：chassis.c 是纯运动控制，不应该知道"帧怎么组"。
 *        组帧和发送统一留在本文件，这样协议改动只影响一处。
 */
static void chassis_report(uint8_t evt, uint8_t arg1, uint8_t arg2)
{
    uint8_t e[3];

    e[0] = evt;
    e[1] = arg1;
    e[2] = arg2;
    send_frame(MSG_EVENT, e, 3U);
}

/**
 * @brief 收到一帧"CRC 校验通过"的数据后，由 Frame_Feed 回调进来。
 * 现在只做一件事：把收到的命令字原样回一个 ACK。
 */
static void on_frame(uint8_t type, uint16_t seq, const uint8_t *payload, uint16_t len)
{
    uint8_t result = 0U;   /* 0=成功，非0表示失败原因（见 ACK 的 result 码） */

    /* 只要收到任何一帧（包括心跳），就说明上位机还活着 */
    s_last_pi_ms = HAL_GetTick();

    switch (type) {
    case MSG_MISSION_CMD:
        result = handle_mission_cmd(payload, len);
        break;

    case MSG_TASK_CODE:
        /* 任务码只用于屏显：必须正好 20 字节。
         * 长度不对就回 2，别让"发错的帧"被当成成功。 */
        if (len == 20U) {
            memset(s_task_code, 0, sizeof(s_task_code));
            memcpy(s_task_code, payload, 20U);
            Screen_SetTaskCode(s_task_code);
            result = 0U;
        } else {
            result = 2U;
        }
        break;

    case MSG_STAGE_PLAN:
        if (len < sizeof(frame_stage_hdr_t)) {
            result = 2U;
        } else {
            result = handle_stage_plan(payload, len);
        }
        break;

    case MSG_WAYPOINT_ADD:
        if (len < sizeof(frame_patch_hdr_t)) {
            result = 2U;
        } else {
            result = handle_waypoint_patch(payload, len);
        }
        break;

    case MSG_VISION_ADJUST:
        if (len < sizeof(frame_vision_t)) {
            result = 2U;
        } else {
            result = handle_vision_adjust(payload, len);
        }
        break;

    case MSG_HEARTBEAT:
        result = 0U;                   /* 上位机心跳：不用做事，回 ACK 即可 */
        break;

    case MSG_SERVO_CMD:
        /* ★舵机角度指令（标定用）：payload = id(1) + deg(2, int16, 0.1°)
         *   id: 0=物料台 1=雷达伸缩 2=云台 3=夹取
         *   例：01 2C 03 → id=1, 0x032C=812 → 81.2°
         * 长度不对回 2；id 越界回 4。 */
        if (len < 3U) {
            result = 2U;
        } else {
            uint8_t id  = payload[0];
            int16_t deg10 = (int16_t)((uint16_t)payload[1] |
                                      ((uint16_t)payload[2] << 8));

            if (id >= SERVO_COUNT) {
                result = 4U;
            } else {
                Servo_SetTarget((ServoId_t)id, (float)deg10 / 10.0f);
                result = 0U;
            }
        }
        break;

    default:
        result = 3U;                   /* ★未知命令要如实回 3，不能一律回 0 */
        break;
    }

    {
        uint8_t ack[4];
        ack[0] = (uint8_t)(seq & 0xFFU);         /* 回传命令 seq 低字节 */
        ack[1] = (uint8_t)((seq >> 8) & 0xFFU);  /* 回传命令 seq 高字节 */
        ack[2] = type;                            /* 命令字原样带回 */
        ack[3] = result;                          /* 结果码：0 = 成功 */
        send_frame(MSG_ACK, ack, 4U);
    }
}

/**
 * @brief 初始化：重置拆帧状态机 + 启动 USART1 接收
 * @note  在任务里、MX_USART1_UART_Init() 之后调用一次。
 */
void LinkTest_Init(void)
{
    s_seq = 0U;
    s_last_hb = 0U;
    s_last_pose_ms = 0U;
    s_pose_cnt = 0U;

    s_cur_stage   = 0U;
    s_fault       = 0U;
    s_last_pi_ms  = HAL_GetTick();   /* 从"现在"开始计时，避免上电就判断链 */

    s_need_stable = 0U;
    s_stable_sent = 0U;
    s_still_armed = 0U;
    s_still_since = 0U;

    Frame_Reset();      /* 清拆帧状态机与统计 */

    /* ★诊断：读复位原因并清掉，用来判断"板子是不是在跑的过程中自己重启了"。
     *   如果车跑一半 yaw 归零、x/y 归零，很可能是 MCU 复位（电机启动拉低电源
     *   导致 BOR 掉电复位最常见）。把这些位报给上位机就能确认。 */
    {
        uint32_t csr = RCC->CSR;
        uint8_t  bits = 0U;

        if ((csr & RCC_CSR_PORRSTF)  != 0U) bits |= 0x01U;  /* 上电复位 */
        if ((csr & RCC_CSR_PINRSTF)  != 0U) bits |= 0x02U;  /* 复位引脚 */
        if ((csr & RCC_CSR_BORRSTF)  != 0U) bits |= 0x04U;  /* ★掉电复位（电压跌落） */
        if ((csr & RCC_CSR_SFTRSTF)  != 0U) bits |= 0x08U;  /* 软件复位 */
        if ((csr & RCC_CSR_IWDGRSTF) != 0U) bits |= 0x10U;  /* 看门狗 */
        if ((csr & RCC_CSR_WWDGRSTF) != 0U) bits |= 0x20U;  /* 窗口看门狗 */
        if ((csr & RCC_CSR_LPWRRSTF) != 0U) bits |= 0x40U;  /* 低功耗 */

        s_rst_cause = bits;
        __HAL_RCC_CLEAR_RESET_FLAGS();
    }
    Nav_Init();         /* 清航点队列 */
    Uart1_Init();       /* 启动 USART1 单字节中断接收 */
    Screen_Init();
    BspCan_Init();
    BspCan_SetRxCallback(Emm_OnCanRx);
    Emm_Init();
    Odom_Init();
    Imu_Init();                     /* 启动 USART6 接收陀螺仪（只给底盘用） */
    Chassis_Init();                 /* ★四台电机全部使能（原来只使能了 1 号） */
    Chassis_SetEventCallback(chassis_report);
#if (SERVO_ENABLE != 0)
    Servo_Init();                   /* ★塔吊舵机：物料盘 + 夹爪，回到初始角度 */
#endif

#if (SQUARE_TEST != 0U)
    /* 写死测试：上电就把四个角压进航点队列，直接进入 RUN，不等串口命令 */
    (void)Nav_PushStage(0U, s_square_pts,
                        (uint8_t)(sizeof(s_square_pts) / sizeof(s_square_pts[0])));
    s_cur_stage   = 0U;
    s_last_stage  = 0U;
    s_last_wp     = 4U;
    s_mission     = MISSION_RUN;
#endif
}

/**
 * @brief 主循环体：收帧 + 定时发心跳
 * @note  每 20ms 调一次。
 *        20ms 是权衡：115200 下一周期最多积压 230 字节（缓冲 512 够用），
 *        而每秒只唤醒 50 次，CPU 开销可忽略。
 */
void LinkTest_Step(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t  b;

    /* 心跳载荷 10 字节：
     *   hb[0] = evt = 0        → 心跳标志
     *   hb[1] = 收到的原始字节数（Uart1_RxTotal 低字节，256 回绕）
     *   hb[2] = 校验通过的帧数（Frame_OkCount 低字节）
     *   hb[3] = 校验失败的帧数（Frame_BadCount 低字节）
     *   hb[4] = 接收错误次数（Uart1_ErrTotal 低字节，ORE/FE/NE）
     *   hb[5] = 任务状态   hb[6] = 航点队列长度
     *   hb[7] = 最近段号   hb[8] = 最近航点数
     *   hb[9] = 电机在线位图，0x0F = 四台全在线 */
    uint8_t  hb[10];

    /* ★临时电机测试（测完删掉）：上电 500ms 起、连续 2 秒、四台各 100rpm。
     *
     * ★★必须一拍只发一台★★：STM32F407 CAN 只有 3 个发送邮箱，
     * 原来在 for 里一口气发 4 条使能 + 4 条转速，尾部两台的命令会被
     * BspCan_SendExt 超时丢掉，表现为"只有两台转"。四台 80ms 轮一圈，
     * 且 Chassis_Init() 已使能全部电机，不需要再逐台发使能帧。
     * 2 秒后用广播一条停全部，避免留着旧转速。 */
 
    // }
//     /* 临时：开机 2 秒后开始来回摆，每秒一次 */
//     /* 每秒换一个舵机、换一个角度 */
// static uint32_t t0; static uint8_t step;
// if ((now - t0) > 1500) {
//     t0 = now;
//     switch (step % 4) {
//     case 0: Servo_SetTarget(SERVO_TRAY,   (step & 4) ? 150 : 30); break;
//     case 1: Servo_SetTarget(SERVO_RADAR,  (step & 4) ? 150 : 30); break;
//     case 2: Servo_SetTarget(SERVO_GIMBAL, (step & 4) ? 150 : 30); break;
//     case 3: Servo_SetTarget(SERVO_GRIP,   (step & 4) ? 100 : 40); break;
//     }
//     step++;
// }

    Emm_Poll(now);              /* 每 20ms 向四台电机要一次位置 */
    BspCan_Poll();              /* 把收到的 CAN 回包派发给 emm_v5 解析 */
    Imu_Update(0.02f);          /* 陀螺仪：角速度预测 + 角度帧修正 */
    Odom_Update();              /* ★里程计：用最新的编码器值更新 x/y/yaw */
    /* ★底盘：RUN 时跟航点走，其它状态一律停 */
    if (s_mission == MISSION_RUN) {
        Chassis_Update();
    } else {
        Chassis_Stop();
    }

#if (SQUARE_TEST != 0U)
    /* 不接上位机：每拍刷新"上位机还活着"的时间，避免 60s 后被误判断链 */
    s_last_pi_ms = now;

    /* 四个角都走完：Chassis_Update 在队列空时已经停了，这里只报一次 DONE */
    if ((s_mission == MISSION_RUN) && Nav_Empty()) {
        s_mission = MISSION_DONE;
        chassis_report(EVT_DONE, 0U, 0U);
    }
#endif

    Screen_Poll();              /* 串口屏：把缓冲里的指令往外推（非阻塞） */
#if (SERVO_ENABLE != 0)
    Servo_Step();               /* 塔吊舵机：当前角度朝目标角度推进一小步（软启动） */
#endif
    /* ① 收帧 */
    while (Uart1_Read(&b, 1) == 1) {
        Frame_Feed(b, on_frame);
    }

    /* ② 位姿 20Hz：每 50ms 一帧（和心跳完全不同频，不能放进同一个 if） */
#if (POSE_ENABLE != 0)
    if ((now - s_last_pose_ms) >= 100U) {
        s_last_pose_ms = now;
        send_pose();
    }
#endif

    /* ③ 停稳上报（Pi 收到 STABLE 才做 AMCL 纠偏）
     * 判定条件：被要求停车 && 四个轮子的指令转速已经都是 0 && 持续 100ms。
     * 用指令转速而不是实测速度，是因为"电机已收到 0"就足够说明它不会继续加速。 */
    if ((s_need_stable != 0U) && (Chassis_IsStill() != false)) {
        if (s_stable_sent == 0U) {
            if (s_still_armed == 0U) {
                s_still_armed = 1U;
                s_still_since = now;
            }
            if ((now - s_still_since) >= 100U) {   /* 连续静止 100ms 才算停稳 */
                uint8_t ev[3];
                ev[0] = EVT_STABLE;                /* evt = 5 */
                ev[1] = s_cur_stage;
                ev[2] = 0U;
                send_frame(MSG_EVENT, ev, 3U);
                s_stable_sent = 1U;                /* 一轮只报一次，别刷屏 */
            }
        }
    } else {
        s_still_armed = 0U;
        s_stable_sent = 0U;
    }

#if (SQUARE_TEST == 0U)   /* 写死测试没有上位机，断链检测必须关掉 */
    /* ④ 断链检测：只在"车在跑"时检查
     *    > 300ms：告警（TODO：等有屏幕后闪灯；现在先不打扰上位机）
     *    > 1500ms：停车 + 置故障，等上位机回来说 RESUME 才继续
     * ★调试期临时把 1500 放大到 60000（60 秒）：手动串口助手发命令有间隔，
     *   否则会误触发断链。比赛前（上位机每 500ms 发心跳）必须改回 1500。 */
    if (s_mission == MISSION_RUN) {
        /* ★必须先比大小再相减：s_last_pi_ms 是在 on_frame 里用"最新的
         *   HAL_GetTick()"写入的，而 now 是本轮循环开头取的快照。
         *   如果同一轮里时钟又走了 1ms，now - s_last_pi_ms 会下溢成
         *   约 42 亿，直接判成"断链 60 秒"，车走一半突然 HOLD。
         *   现象：帧明明一直在收（rx/ok 都在涨），却报 LINK_LOST，
         *         而且时有时无 —— 取决于那一轮有没有跨毫秒。 */
        uint32_t age = (now >= s_last_pi_ms) ? (now - s_last_pi_ms) : 0U;
        if (age > 60000U) {
            s_mission     = MISSION_HOLD;
            s_fault      |= FAULT_LINK_LOST;
            s_need_stable = 1U;                /* 停车了，通知 Pi 我停稳了 */
            s_stable_sent = 0U;
            s_still_armed = 0U;
            Screen_SetHint("LINK LOST");
        } else if (age <= 300U) {
            Screen_SetHint("");                /* 链路正常：清掉提示 */
        }
    }
#endif  /* SQUARE_TEST == 0U */

    /* ④-b CAN 诊断帧（0x85），每 500ms 一帧
     * 内容：TEC / REC / LEC / 发送失败次数 / 四台回包计数
     * 用途：顿挫时一眼看出是"总线误码"还是"某台不回包"。 */
    if ((now - s_last_diag) >= 500U) {
        uint8_t cd[8];
        uint8_t tec = 0U, rec = 0U, lec = 0U;
        uint32_t txf = 0U;

        s_last_diag = now;
        BspCan_Diag(&tec, &rec, &lec, &txf);
        cd[0] = tec;
        cd[1] = rec;
        cd[2] = (uint8_t)(txf & 0xFFU);
        cd[3] = lec;
        Emm_ReplyCounts(&cd[4]);
        send_frame(MSG_CAN_DIAG, cd, 8U);

#if (SERVO_ENABLE != 0)
        /* ★同时上报四路舵机当前角度（0.1°），标定时对着看 */
        {
            uint8_t sd[2U * SERVO_COUNT];
            uint8_t k;

            for (k = 0U; k < SERVO_COUNT; k++) {
                int16_t a10 = (int16_t)(Servo_GetAngle((ServoId_t)k) * 10.0f);
                sd[k * 2U]      = (uint8_t)((uint16_t)a10 & 0xFFU);
                sd[k * 2U + 1U] = (uint8_t)(((uint16_t)a10 >> 8) & 0xFFU);
            }
            send_frame(MSG_SERVO_ST, sd, (uint16_t)sizeof(sd));
        }
#endif
    }

    /* ⑤ 串口屏内容（内部有 dirty 判断，内容没变就不会真发） */
    switch (s_mission) {
    case MISSION_RUN:   Screen_SetState("RUN");   break;
    case MISSION_HOLD:  Screen_SetState("HOLD");  break;
    case MISSION_DONE:  Screen_SetState("DONE");  break;
    case MISSION_FAULT: Screen_SetState("FAULT"); break;
    default:            Screen_SetState("IDLE");  break;
    }
    Screen_SetStage(s_cur_stage);

    /* ── 2) 到点就发心跳 ──
     * 用"当前时间 - 上次时间 >= 周期"而不是定时器，
     * 这样即使任务偶尔被拖慢，也不会累积漂移。 */
    if ((now - s_last_hb) >= HB_MS) {
        s_last_hb = now;

        hb[0] = 0U;                            /* evt=0：心跳 */
        /* ★改成 16 位，才能判断"线到底通不通"：
         *   8 位计数器对 256 取模，收到 256 字节和收到 0 字节显示一样，
         *   之前就是被这个骗过好几次。 */
        hb[1] = (uint8_t)(Uart1_RxTotal() & 0xFFU);          /* 收字节 低字节 */
        hb[2] = (uint8_t)((Uart1_RxTotal() >> 8) & 0xFFU);   /* 收字节 高字节 */
        hb[3] = (uint8_t)(Frame_OkCount() & 0xFFU);          /* 好帧 低字节 */
        hb[4] = (uint8_t)((Frame_OkCount() >> 8) & 0xFFU);   /* 好帧 高字节 */
        hb[5] = (uint8_t)s_mission;              /* 任务状态 */
        hb[6] = (uint8_t)Nav_Count();            /* 队列里有几个点 */
        hb[7] = Uart1_RxState();                 /* 0x20=已武装等字节, 0x22=正在收 */
        hb[8] = s_rst_cause;                     /* 复位原因位图 */
        hb[9] = (uint8_t)Emm_OnlineMask();       /* 电机在线位图：0x0F=四台全在线 */
        send_frame(MSG_EVENT, hb, 10U);  /* evt=0 即心跳 */
    }

     }
    