/**
 * @file    frame.h
 * @brief   上下位机通信协议：帧格式、CRC、组帧、拆帧
 *
 * ── 帧长什么样 ────────────────────────────────────────────────────────
 *
 *   字节:   0    1    2     3     4  5    6  7    8 ... 8+len-1   末尾2字节
 *        ┌────┬────┬────┬────┬─────┬─────┬───────────┬──────────┐
 *        │ AA │ 55 │ver │type│ seq │ len │  payload  │  crc16   │
 *        └────┴────┴────┴────┴─────┴─────┴───────────┴──────────┘
 *         帧头(2)      多字节都是小端          变长        小端
 *
 *   - 帧头 AA 55：用来在字节流里"重新对齐"，收到之前的内容全丢
 *   - ver       ：协议版本，对不上直接丢帧（防止旧程序连新程序）
 *   - type      ：这条命令干什么（见下面 MSG_xxx）
 *   - seq       ：发送序号，每次发一帧 +1，用来配对和排查丢帧
 *   - len       ：payload 长度，0~224。★收到后必须先校验上限再用
 *   - crc16     ：CRC16-CCITT，覆盖范围是 ver..payload（6+len 字节），
 *                 不含帧头也不含自己，两端必须完全一致
 *
 * ── 为什么多字节用小端 ────────────────────────────────────────────────
 *   STM32 和树莓派（ARM64/x86）都是小端，直接内存拷贝即可，
 *   不需要做字节序转换。Python 侧用 struct 的 '<' 前缀就是这个意思。
 */
#ifndef FRAME_H
#define FRAME_H

#include <stdint.h>

/* ---------------- 帧结构常量 ---------------- */
#define FRAME_MAGIC0        0xAAU   /* 帧头第 1 字节 */
#define FRAME_MAGIC1        0x55U   /* 帧头第 2 字节 */
#define FRAME_VERSION       0x01U   /* 协议版本 */
#define FRAME_MAX_PAYLOAD   224U    /* payload 上限，超了直接丢帧（防越界） */
#define FRAME_HDR_LEN       8U      /* 帧头 + ver + type + seq + len 共 8 字节 */

/* ---------------- 命令字：上位机 → 下位机 ---------------- */
#define MSG_TASK_CODE       0x10U   /* 4 组任务码，仅用于串口屏显示 */
#define MSG_STAGE_PLAN      0x11U   /* 某一段的任务：动作 + 颜色 + 环号 + 航点 */
#define MSG_WAYPOINT_ADD    0x12U   /* 比赛中临时追加航点（改道） */
#define MSG_MISSION_CMD     0x13U   /* 开始 / 暂停 / 继续 / 中止 / 清空 */
#define MSG_HEARTBEAT       0x14U   /* 上位机心跳（证明它还活着） */
#define MSG_VISION_ADJUST   0x15U   /* 视觉对位偏移（抓取前，可能连发 2~3 次） */
#define MSG_SERVO_CMD       0x16U   /* ★舵机角度指令（标定/调试用）：id(1) + deg(2，0.1°) */
#define MSG_CRANE_CMD       0x17U   /* ★塔吊 CAN 电机指令：cmd(1)+轴(1)+...（调试用） */

/* ---------------- 命令字：下位机 → 上位机 ---------------- */
#define MSG_POSE            0x80U   /* 位姿上报，20Hz */
#define MSG_EVENT           0x81U   /* 事件上报（到位/抓放成功/故障/心跳） */
#define MSG_ACK             0x82U
#define MSG_CAN_DIAG        0x85U   /* ★诊断：CAN 错误计数 + 每台回包数 */
#define MSG_SERVO_ST        0x86U   /* ★舵机状态：4 路当前角度（int16，0.1°）×4 = 8 字节 */
#define MSG_CRANE_ST        0x87U   /* ★塔吊电机状态：lift脉冲(4)+ext脉冲(4)+在线位图(1)+保留(1) */
#define MSG_CRANE_HOME      0x88U   /* ★塔吊回零状态/参数：状态(2)+有效(2)+参数(15×2)+4C应答(2)+诊断(16×2) */
#define MSG_WHEELS          0x8AU   /* 10 Hz，LF RF LB RB 原始电机方向，计数、命令和位置回包次数 */
#define MSG_CAN_RAW         0x89U   /* 调试：最近收到的原始 CAN 帧 */

/* ---------------- 0x12 的 mode 字段 ----------------
 * "追加"和"替换"是两种完全不同的语义，混用会让车走回头路：
 *   追加：中途绕障，在队尾补两个点，原有进度不动
 *   替换：AMCL 纠偏后重规划，把"当前段还没走完的点"整体换掉
 */
#define WP_MODE_APPEND      0U      /* 追加到队尾 */
#define WP_MODE_REPLACE     1U      /* 替换当前段剩余航点 */

/* ---------------- EVENT(0x81) 的子事件码（payload[0]） ----------------
 * payload 统一 3 字节：{ evt, arg1, arg2 }
 */
#define EVT_HEARTBEAT       0U      /* 心跳（arg1/arg2 调试用计数） */
#define EVT_ARRIVED         1U      /* 到位       arg1=段号 arg2=点序 */
#define EVT_STAGE_DONE      2U      /* 一段做完   arg1=段号 */
#define EVT_GRAB_OK         3U      /* 抓取成功   arg1=段号 arg2=物料序号 */
#define EVT_PLACE_OK        4U      /* 放置成功   arg1=段号 arg2=环号 */
#define EVT_STABLE          5U      /* ★停稳确认 ar1=段号 —— Pi 收到后才做 AMCL 纠偏 */
#define EVT_FAULT           6U      /* 故障       arg1=故障码低字节 */
#define EVT_DONE            7U      /* 全部完成   arg1=抓取数 arg2=放置数 */
#define EVT_VISION_DONE     9U      /* 视觉对位动作做完 arg1=段号 */

/* ---------------- fault 位（在 POSE / EVT_FAULT 里上报） ---------------- */
#define FAULT_LINK_LOST     0x0001U /* 上位机断链 */
#define FAULT_MOTOR_OFF     0x0002U /* 有电机掉线 */
#define FAULT_SLIP          0x0004U /* 检测到打滑 */
#define FAULT_VISION_FAIL   0x0008U /* 视觉对位失败 */
#define FAULT_IMU_OFF       0x0010U /* 陀螺仪无效 */
#define FAULT_HEADING       0x0020U /* 直行时航向偏差超限 */

/* ── 0x11 段任务表：头 12 字节 ── */
typedef struct __attribute__((packed)) {
    uint8_t stage;      /* 0..7 */
    uint8_t action;     /* 1扫码 2抓 3放 4码垛 5回库 */
    uint8_t wp_count;   /*后面跟几个航向*/
    uint8_t reserved;
    uint8_t color[3];   /* 三个物料的颜色顺序 1..6 */
    uint8_t ring[3];    /* 三个放置环号 1..6 */
    uint8_t reserved2[2];
}frame_stage_hdr_t;    /*12字节*/  

 /*——单个航点8字节——*/
typedef struct __attribute__((packed)) {  
    int16_t x_mm;
    int16_t y_mm;
    int16_t yaw_ddeg;    /* 0.1°，900 = 90.0° */
    uint8_t flags;       /* bit0 到位停 / bit1 可横移 / bit2 末点 */
    uint8_t reserved;
} frame_wp_t;     

/* ── 0x12 航点补丁：头 4 字节 ── */
typedef struct __attribute__((packed)) {
    uint8_t mode;       /* 0 = 追加 / 1 = 替换当前段剩余 */
    uint8_t stage;      /* 目标段号 */
    uint8_t wp_count;   /* 后面跟几个航点 */
    uint8_t reserved;
} frame_patch_hdr_t;    /* 4 字节 */

/* ── 0x15 视觉对位偏移：6 字节 ── */
typedef struct __attribute__((packed)) {
    int16_t dx_mm;      /* 车体右为正（或按约定，两端必须一致） */
    int16_t dy_mm;      /* 车体前为正 */
    uint8_t flags;      /* bit0 对位成功 / bit1 目标丢失 */
    uint8_t reserved;
} frame_vision_t;       /* 6 字节 */

/* ── 0x80 位姿上报：16 字节 ── */
typedef struct __attribute__((packed)) {
    int16_t  x_mm;        /* 场地坐标 X */
    int16_t  y_mm;        /* 场地坐标 Y */
    int16_t  yaw_ddeg;    /* 朝向 0.1°：900 = 90.0° */
    int16_t  vx_mmps;     /* 当前速度（调试用） */
    int16_t  vy_mmps;
    uint8_t  state;       /* 任务状态，接 s_mission */
    uint8_t  stage;       /* 第几段 */
    uint8_t  enc_mask;    /* 四轮编码器在线位图，0x0F=全好 */
    uint8_t  imu_ok;      /* 陀螺仪有效 */
    uint16_t fault;       /* 故障码 */
} frame_pose_t;           /* 5×2 + 4 + 2 = 16 字节 */

/* ★编译期校验：结构体少写 packed 会因对齐变大，帧长就变了，上位机解析全错 */
_Static_assert(sizeof(frame_pose_t)       == 16U, "frame_pose_t must be 16 bytes");
_Static_assert(sizeof(frame_stage_hdr_t)  == 12U, "frame_stage_hdr_t must be 12 bytes");
_Static_assert(sizeof(frame_wp_t)         ==  8U, "frame_wp_t must be 8 bytes");
_Static_assert(sizeof(frame_patch_hdr_t)  ==  4U, "frame_patch_hdr_t must be 4 bytes");
_Static_assert(sizeof(frame_vision_t)     ==  6U, "frame_vision_t must be 6 bytes");
/**
 * @brief 收帧回调原型
 * @param type     命令字（就是帧里的 type 字段）
 * @param seq      这一帧的发送序号（来自帧头 seq 字段，小端已拼好，用于命令配对）
 * @param payload  载荷首地址（指向内部缓冲，回调返回后失效，别存指针）
 * @param len      载荷长度
 * @note  回调在调用 Frame_Feed 的那个任务上下文里执行，不在中断里。
 */
typedef void (*frame_rx_cb_t)(uint8_t type, uint16_t seq, const uint8_t *payload, uint16_t len);

/**
 * @brief 算 CRC16-CCITT（初值 0xFFFF，多项式 0x1021，不反射、不异或输出）
 * @note  自检向量：Frame_Crc16((const uint8_t*)"123456789", 9) == 0x29B1
 *        如果这个不对，后面所有帧都会"收得到但校验失败"。
 */
uint16_t Frame_Crc16(const uint8_t *data, uint16_t len);

/**
 * @brief 把一条命令组装成完整的一帧
 * @param type     命令字
 * @param payload  载荷（可为 0，当 len=0 时）
 * @param len      载荷长度，必须 <= FRAME_MAX_PAYLOAD
 * @param seq      发送序号
 * @param out      输出缓冲，调用者保证至少 8+len+2 字节
 * @return         这一帧的总字节数；参数非法返回 0
 */
uint16_t Frame_Encode(uint8_t type, const uint8_t *payload, uint16_t len,
                      uint16_t seq, uint8_t *out);

/** @brief 清空拆帧状态机与统计（初始化时调一次） */
void Frame_Reset(void);

/**
 * @brief 喂一个字节给拆帧状态机
 * @param b   刚收到的字节
 * @param cb  凑齐一帧且 CRC 正确时回调；可以传 0 表示只校验不处理
 * @note  这个函数是"吃字节"的，不阻塞、不分配内存，
 *        所以既能在任务里调，也能在中断里调（我们是任务里调）。
 */
void Frame_Feed(uint8_t b, frame_rx_cb_t cb);

/** @brief 收到并通过 CRC 的总帧数（调试用：在涨说明协议通了） */
uint32_t Frame_OkCount(void);

/** @brief 帧头/版本/长度/CRC 出错的总次数（调试用：在涨说明有脏数据或对端不一致） */
uint32_t Frame_BadCount(void);

#endif /* FRAME_H */
