/**
 * @file    imu.c
 * @brief   HWT101 陀螺仪驱动 —— 增量累积式航向（抗回绕）
 *
 * ══════════════════════════════════════════════════════════════════════
 * 一、这颗模块的实际行为（实测结论）
 * ══════════════════════════════════════════════════════════════════════
 *
 *   · 一直发 0x55 0x53 帧（11 字节），帧内的 8 个数据字节里：
 *       d0..d1 = 0
 *       d2..d3 = 0
 *       d4..d5 = 角度值（LSB = 180/32768 度）
 *       d6..d7 = 固定值，忽略
 *
 *   · 它报的是【角度】不是【角速度】。早期按角速度积分导致 yaw 乱漂。
 *
 *   · ★它在 ±180° 附近会跳变：实测转到 174.6° 后直接变成 0.0°。
 *
 * ══════════════════════════════════════════════════════════════════════
 * 二、为什么用"增量累积"而不是"直接取绝对值"
 * ══════════════════════════════════════════════════════════════════════
 *
 *   直接取绝对值（yaw = 读数 - 上电零点）的后果：
 *     模块一跳到 0，车头就以为自己是 0°，航向环立刻疯转。
 *
 *   增量累积：
 *     yaw += norm180(本次读数 - 上次读数)
 *   只要模块的跳变被识别出来并丢掉，yaw 就一直是连续的。
 *
 *   跳变识别规则：
 *     单帧变化 > 90°  → 认为是模块回绕/脏数据，这一帧不算
 *     连续 3 帧都 > 90° → 认为模块真的换了基准，重新取参考点
 *                          （这样它彻底复位一次也不会把 yaw 冻住）
 *
 * ══════════════════════════════════════════════════════════════════════
 * 三、上电
 * ══════════════════════════════════════════════════════════════════════
 *   第一帧只用来记参考点，yaw 从 0° 开始 —— 符合"上电时车头 = 0°"的约定。
 *
 * ══════════════════════════════════════════════════════════════════════
 * 四、可信度
 * ══════════════════════════════════════════════════════════════════════
 *   500ms 内收到过有效帧 → Imu_Ok() = true，odom 才敢用；
 *   否则 odom 自动退回四轮差，车不会因为陀螺仪掉线而失控。
 */
#include "imu.h"
#include "usart.h"          /* huart6 */
#include "main.h"           /* HAL_GetTick */
#include <math.h>           /* fabsf */

/* ── 帧格式 ── */
#define IMU_FRAME_LEN   11U
#define IMU_HDR         0x55U
#define IMU_TYPE_GYRO   0x53U
#define IMU_TYPE_ANGLE  0x54U

/* d4..d5 换算：32768 个单位 = 180 度 */
#define IMU_ANGLE_LSB   (180.0f / 32768.0f)

/* 单帧变化超过这个值就认为是跳变（车最快 400°/s，50Hz 帧率下每帧 8°） */
#define IMU_MAX_STEP_DEG  90.0f

/* 连续多少帧都判跳变 → 认为模块真的换基准了，重新取参考 */
#define IMU_JUMP_REBASE   3U

/* 超过这么久没收到有效帧，就认为陀螺仪不可信 */
#define IMU_TIMEOUT_MS    500U

/* ★方向修正：如果实测"往左转 yaw 却变小"，把这里改成 -1.0f */
#define IMU_YAW_SIGN      (1.0f)

/* ── 解析状态 ── */
static uint8_t  s_buf[IMU_FRAME_LEN];
static uint8_t  s_idx;                  /* 0 = 正在等帧头 */

/* ── 航向累积 ── */
static volatile float    s_yaw_deg;     /* 连续的航向（度，[-180,180]） */
static volatile float    s_prev_raw;    /* 上一帧的模块读数（度） */
static volatile uint8_t  s_prev_valid;  /* 1 = 已有参考点 */
static volatile uint8_t  s_jump_cnt;    /* 连续跳变计数 */
static volatile uint32_t s_last_ms;     /* 最近一次收到有效帧的时刻 */

/* ── 临时诊断（调好后可删）── */
static volatile uint8_t  s_rx_bytes;    /* 收到多少字节 */
static volatile uint8_t  s_frame_cnt;   /* 收到多少有效帧 */
static volatile int16_t  s_raw_d4;      /* d4..d5 原始值 */

/* 单字节接收缓冲 */
static uint8_t s_rx_byte;

/** 小端拼 int16 */
static int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/** 规整到 [-180, 180] */
static float norm180f(float a)
{
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/** 校验并解析一整帧 */
static void imu_parse(const uint8_t *f)
{
    uint8_t sum = 0U;
    uint8_t i;
    uint8_t type = f[1];

    /* 校验和：前 10 字节之和的低 8 位 */
    for (i = 0U; i < (IMU_FRAME_LEN - 1U); i++) {
        sum = (uint8_t)(sum + f[i]);
    }
    if (sum != f[IMU_FRAME_LEN - 1U]) {
        return;                         /* 校验错：丢掉 */
    }

    if ((type == IMU_TYPE_GYRO) || (type == IMU_TYPE_ANGLE)) {
        float raw = (float)le16(&f[6]) * IMU_ANGLE_LSB * IMU_YAW_SIGN;

        s_raw_d4  = le16(&f[6]);
        s_last_ms = HAL_GetTick();
        s_frame_cnt++;

        if (s_prev_valid == 0U) {
            /* 第一帧：只记参考点，yaw 从 0 开始 */
            s_prev_raw   = raw;
            s_prev_valid = 1U;
            s_yaw_deg    = 0.0f;
            s_jump_cnt   = 0U;
            return;
        }

        {
            float d = norm180f(raw - s_prev_raw);   /* 这一帧转了多少度 */

            if (fabsf(d) > IMU_MAX_STEP_DEG) {
                /* 跳变：可能是模块回绕，也可能真的换了基准 */
                s_jump_cnt++;
                if (s_jump_cnt >= IMU_JUMP_REBASE) {
                    s_prev_raw = raw;       /* 连着跳：重新取参考，yaw 不动 */
                    s_jump_cnt = 0U;
                }
                /* 这一帧不算进 yaw */
            } else {
                s_jump_cnt = 0U;
                s_prev_raw = raw;
                s_yaw_deg  = norm180f(s_yaw_deg + d);
            }
        }
    }
    /* 其它类型（时间/加速度）不管 */
}

void Imu_Init(void)
{
    s_idx        = 0U;
    s_yaw_deg    = 0.0f;
    s_prev_raw   = 0.0f;
    s_prev_valid = 0U;              /* 第一帧会建立参考点 */
    s_jump_cnt   = 0U;
    s_last_ms    = HAL_GetTick();
    s_rx_bytes   = 0U;
    s_frame_cnt  = 0U;
    s_raw_d4     = 0;

    /* 启动单字节中断接收 */
    (void)HAL_UART_Receive_IT(&huart6, &s_rx_byte, 1U);
}

void Imu_OnRxByteFromIsr(void)
{
    uint8_t b = s_rx_byte;

    s_rx_bytes++;

    if (s_idx == 0U) {
        if (b == IMU_HDR) {             /* 只在帧首认 0x55 */
            s_buf[0] = b;
            s_idx = 1U;
        }
    } else {
        s_buf[s_idx++] = b;
        if (s_idx >= IMU_FRAME_LEN) {
            imu_parse(s_buf);
            s_idx = 0U;                 /* 重新找帧头 */
        }
    }

    (void)HAL_UART_Receive_IT(&huart6, &s_rx_byte, 1U);
}

void Imu_OnRxError(void)
{
    /* 先读 SR 再读 DR 清 ORE，否则会一直报错、字节再也收不到 */
    (void)huart6.Instance->SR;
    (void)huart6.Instance->DR;

    s_idx = 0U;
    (void)HAL_UART_Receive_IT(&huart6, &s_rx_byte, 1U);
}

void Imu_Update(float dt_s)
{
    /* yaw 在中断里按"增量累积"算好了，这里不需要做事。
     * 保留这个函数是为了接口稳定（调用节奏不变）。 */
    (void)dt_s;
}

float Imu_YawDeg(void)
{
    return s_yaw_deg;
}

bool Imu_Ok(void)
{
    return ((HAL_GetTick() - s_last_ms) < IMU_TIMEOUT_MS);
}

void Imu_ResetYaw(void)
{
    /* 只把"累积出来的航向"清零，不动 s_prev_raw ——
     * 这样下一帧的增量还是从上一帧算起，不会因为清零而丢一帧的角度。 */
    s_yaw_deg  = 0.0f;
    s_jump_cnt = 0U;
}

/* ── 临时诊断 ── */

uint8_t Imu_DebugState(void)
{
    if (s_rx_bytes == 0U) {
        return 0U;                      /* 一个字节都没收到 */
    }
    if (Imu_Ok()) {
        return 1U;                      /* 正常 */
    }
    return 2U;                          /* 有字节但没解析出有效帧 */
}

int16_t Imu_RawD0(void)
{
    return 0;                           /* d0..d1 实测恒为 0 */
}

int16_t Imu_RawD4(void)
{
    return s_raw_d4;
}

void Imu_GetGyroRaw(uint8_t *out)
{
    (void)out;                          /* 已不需要，保留接口 */
}
