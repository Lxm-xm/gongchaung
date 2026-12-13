/**
 * @file    emm_v5_wrap.c
 * @brief   官方 Emm_V5 驱动的适配层实现
 *
 * 只做两件事：
 *   1) 提供 can_SendCmd()：官方 Emm_V5.c 里每个命令最终都调它发 CAN。
 *      官方把「电机地址」放在 cmd[0]，这里把地址搬进 CAN 扩展帧 ID(addr<<8)，
 *      剩下字节作为数据段发出去。
 *   2) 用官方 API 重新实现原工程那套 Emm_xxx 接口，并补上官方没有的
 *      「位置追踪」和「在线检测」。
 */
#include "emm_v5_wrap.h"
#include "emm_v5.h"     /* 官方 API */
#include "bsp_can.h"    /* BspCan_SendExt */
#include <string.h>

/* 节点地址：下标 0=左前 1=右前 2=左后 3=右后（和官方电机拨码一致）
 *           4=塔吊上下伸缩（地址 5）  5=塔吊前后伸缩（地址 6） */
static const uint8_t s_node[EMM_NODE_TOTAL] = { 1U, 2U, 3U, 4U, 5U, 6U };

/* ── can_SendCmd：官方命令最终都调这里 ── */
/* 最近一次发送是否成功（0=成功 1=超时被丢）。
 * ★必须有这个：CAN 只有 3 个发送邮箱，一次连发 4 条时后面的会被丢，
 *   如果不管成败都记 "已发送"，丢掉的命令就永远不会再发 ——
 *   表现就是"固定后两台电机不转"。 */
static uint8_t s_send_fail;

void can_SendCmd(volatile uint8_t *cmd, uint8_t len)
{
    uint8_t addr = cmd[0];
    s_send_fail = BspCan_SendExt(((uint32_t)addr << 8),
                                 (const uint8_t *)&cmd[1], (uint8_t)(len - 1U));
}

/** 取最近一次发送结果：0=成功 1=失败 */
uint8_t Emm_LastSendFailed(void)
{
    return s_send_fail;
}

/* ── 位置追踪（官方 API 只负责发「读位置」请求，回包解析得自己实现） ── */
#define ENC_PER_REV 65536L

static int32_t  s_pos[EMM_NODE_TOTAL];     /* 解卷绕后的累计脉冲 */
static int32_t  s_raw[EMM_NODE_TOTAL];     /* 上一次的原始单圈值 */
static uint32_t s_last_rx[EMM_NODE_TOTAL]; /* 最近一次收到回包的时刻 */
static uint8_t  s_online;                  /* bit0..5 在线位图 */
static uint32_t s_rx_cnt[EMM_NODE_TOTAL];  /* 每台回包次数（诊断用） */

static int32_t unwrap(int32_t raw, int32_t last)
{
    int32_t d = raw - last;
    if (d >  (ENC_PER_REV / 2)) d -= ENC_PER_REV;   /* 大跳变小 → 正转 */
    if (d < -(ENC_PER_REV / 2)) d += ENC_PER_REV;   /* 小跳变大 → 反转 */
    return d;
}

void Emm_Init(void)
{
    uint8_t i;
    memset(s_pos, 0, sizeof(s_pos));
    memset(s_raw, 0, sizeof(s_raw));
    for (i = 0U; i < EMM_NODE_TOTAL; i++) {
        /* 标成"2 秒前"，避免上电头 200ms 误报"全部在线" */
        s_last_rx[i] = HAL_GetTick() - 2000U;
    }
    s_online = 0U;
}

uint8_t Emm_Enable(uint8_t idx, bool en)
{
    if (idx >= EMM_NODE_TOTAL) return 1U;
    Emm_V5_En_Control(s_node[idx], en, false);   /* snF=false：不启用多机同步 */
    return s_send_fail;                          /* ★同样把真实发送结果报上去 */
}

uint8_t Emm_SetSpeed(uint8_t idx, int16_t rpm)
{
    uint8_t  dir;
    uint16_t vel;

    if (idx >= EMM_NODE_TOTAL) return 1U;

    /* 官方 Vel_Control：dir=0 CW / 1 CCW，vel 为无符号 0~5000RPM */
    dir = (rpm >= 0) ? 0U : 1U;
    vel = (rpm >= 0) ? (uint16_t)rpm : (uint16_t)(-(int32_t)rpm);
    Emm_V5_Vel_Control(s_node[idx], dir, vel, EMM_ACC, false);
    return s_send_fail;                 /* ★把"有没有真发出去"报上去 */
}

/**
 * @brief 下发转速，但【先不执行】，等 Emm_TriggerSync() 统一触发
 * @note  Emm_V5 速度命令的最后一个参数 snF 就是"多机同步标志"：
 *        snF=true  → 电机只把命令存起来，收到同步触发才动
 *        snF=false → 收到就立刻动（四台之间天然差几十毫秒）
 *
 *        用法：先把四台的命令都发下去（snF=true），
 *              再调一次 Emm_TriggerSync()（广播 FF 66），
 *        四台就在同一时刻开始转。
 */
uint8_t Emm_SetSpeedSync(uint8_t idx, int16_t rpm)
{
    uint8_t  dir;
    uint16_t vel;

    if (idx >= EMM_NODE_TOTAL) return 1U;

    dir = (rpm >= 0) ? 0U : 1U;
    vel = (rpm >= 0) ? (uint16_t)rpm : (uint16_t)(-(int32_t)rpm);
    Emm_V5_Vel_Control(s_node[idx], dir, vel, EMM_ACC, true);   /* ★snF = true */
    return 0U;
}

/**
 * @brief 广播"同步触发"：让所有缓存的命令同时执行
 */
void Emm_TriggerSync(void)
{
    Emm_V5_Synchronous_motion(0U);      /* 地址 0 = 广播 */
}

uint8_t Emm_AllStop(void)
{
    Emm_V5_Stop_Now(0U, false);   /* 地址 0 = 广播，四台一起停 */
    return 0U;
}

void Emm_Poll(uint32_t now_ms)
{
    uint8_t i;
    static uint8_t s_crane_div;             /* 塔吊查询分频计数 */

    /* ① 在线判定：400ms 内收到过回包就算在线 */
    s_online = 0U;
    for (i = 0U; i < EMM_NODE_TOTAL; i++) {
        if ((now_ms - s_last_rx[i]) < 400U) {   /* ★窗口 200→400ms：轮转 80ms 一圈，
                                                 *   原来余量只有 40ms，丢两包就误判断线
                                                 *   → 车一顿一顿。放宽后能容忍连续丢 4 包。 */
            s_online |= (uint8_t)(1U << i);
        }
    }

    /* ② 四台**同一拍**查询位置。
     *
     * ★为什么不能轮转（一次只问一台）：
     *   里程计是拿四个轮子的位移算横移的：
     *       dy = (-LF +RF +LB -RR) / 4
     *   如果四个轮子的位置来自不同时刻，本身就是错的。
     *   轮转查询时四台相隔 20ms 采样，车速 490mm/s 时时间错位累计 60ms
     *   → 位移错位约 29mm → 算出来的 dy 带 ±7mm 的假摆动
     *   （实测 y 在 ±8mm 来回跳，而 yaw 很稳，就是这个问题）。
     *   四台一口气问完，采样时刻差 < 1ms，假摆动就消失了。
     *
     * ★为什么现在可以连着发 4 条：
     *   以前一口气发 4 条会把 3 个发送邮箱塞满、后两条被丢（那是"调速命令"
     *   被丢，导致后两台电机不转）。现在：
     *     · 调速命令每拍最多发 RPM_SEND_MAX=2 条，不再抢邮箱
     *     · 所有发送都带"失败不记账、下一拍重试"
     *     · 在线窗口 400ms + 100ms 迟滞，偶发丢一包也不会误判断线
     */
    for (i = 0U; i < EMM_COUNT; i++) {
        Emm_V5_Read_Sys_Params(s_node[i], S_CPOS);
    }

    /* ③ 塔吊两台（上下 / 前后）每 4 拍查一次（80ms）。
     *   它们动作慢，不需要 20ms 的位置；省下的发送机会留给底盘四轮，
     *   避免邮箱挤占导致底盘掉包。 */
    s_crane_div++;
    if ((s_crane_div & 0x03U) == 0U) {
        Emm_V5_Read_Sys_Params(s_node[EMM_CRANE_LIFT], S_CPOS);
        Emm_V5_Read_Sys_Params(s_node[EMM_CRANE_EXT],  S_CPOS);
    }

}

void Emm_OnCanRx(uint32_t id, const uint8_t *d, uint8_t len)
{
    uint8_t  node = (uint8_t)((id >> 8) & 0xFFU);   /* 从 CAN ID 取回地址 */
    uint8_t  idx;
    uint32_t v;
    int32_t  raw;

    /* 只处理位置回包：d[0]=0x36，长度至少 7 */
    if (len < 7U) return;
    if (d[0] != 0x36U) return;

    /* 是我们要管的电机之一吗（6 台：底盘 4 + 塔吊 2） */
    for (idx = 0U; idx < EMM_NODE_TOTAL; idx++) {
        if (s_node[idx] == node) break;
    }
    if (idx >= EMM_NODE_TOTAL) return;

    s_last_rx[idx] = HAL_GetTick();
    s_rx_cnt[idx]++;                    /* 诊断：这台回过几次包 */

    /* 位置值大端 32 位，d[1] 是符号 */
    v   = ((uint32_t)d[2] << 24) | ((uint32_t)d[3] << 16) |
          ((uint32_t)d[4] << 8)  |  (uint32_t)d[5];
    raw = (d[1] != 0U) ? -(int32_t)v : (int32_t)v;

    s_pos[idx] += unwrap(raw, s_raw[idx]);
    s_raw[idx]  = raw;
}

int32_t Emm_PosTotal(uint8_t idx)
{
    return (idx < EMM_NODE_TOTAL) ? s_pos[idx] : 0;
}

uint8_t Emm_OnlineMask(void)
{
    /* ★只返回底盘四位的 bit0..3：
     *   底盘用它判"四台是否齐全"（!= 0x0F 就停车），
     *   塔吊掉线不应该让底盘停，所以这里把高两位掩掉。 */
    return (uint8_t)(s_online & 0x0FU);
}

uint8_t Emm_OnlineMaskAll(void)
{
    return s_online;
}

uint8_t Emm_OnlineIdx(uint8_t idx)
{
    if (idx >= EMM_NODE_TOTAL) return 0U;
    return (uint8_t)((s_online >> idx) & 0x01U);
}

/* ══════════════════════════════════════════════════════════════════
 * 塔吊：位置模式 / 回零
 * ══════════════════════════════════════════════════════════════════ */

uint8_t Emm_PosControl(uint8_t idx, int8_t dir, uint16_t rpm, uint8_t acc,
                       uint32_t pulses, uint8_t mode, uint8_t sync)
{
    if (idx >= EMM_NODE_TOTAL) {
        return 1U;
    }
    if (rpm > 3000U) {
        rpm = 3000U;                    /* 手册上限 0x0BB8 = 3000RPM */
    }
    if (mode > 2U) {
        mode = 2U;
    }

    Emm_V5_Pos_Control(s_node[idx],
                       (dir >= 0) ? 0U : 1U,   /* 0=CW 1=CCW */
                       rpm,
                       acc,
                       pulses,
                       mode,
                       (sync != 0U));
    return s_send_fail;                 /* 0=已发出去 1=邮箱满，下一拍重试 */
}

uint8_t Emm_Home(uint8_t idx, uint8_t mode)
{
    if (idx >= EMM_NODE_TOTAL) {
        return 1U;
    }
    if (mode > 5U) {
        mode = 5U;
    }
    Emm_V5_Origin_Trigger_Return(s_node[idx], mode, false);
    return s_send_fail;
}

uint8_t Emm_ClearPos(uint8_t idx)
{
    if (idx >= EMM_NODE_TOTAL) {
        return 1U;
    }
    Emm_V5_Reset_CurPos_To_Zero(s_node[idx]);
    /* 本地记录也要清，否则解卷绕会算出一个巨大的跳变 */
    s_pos[idx] = 0;
    s_raw[idx] = 0;
    return s_send_fail;
}

uint8_t Emm_StopIdx(uint8_t idx)
{
    if (idx >= EMM_NODE_TOTAL) {
        return 1U;
    }
    Emm_V5_Stop_Now(s_node[idx], false);
    return s_send_fail;
}

/**
 * @brief 读四台电机的回包次数（诊断用）
 * @param out 至少 4 字节，按 0..3 顺序写入"低 8 位计数"
 * @note  用法：两次读数相减 = 这段时间每台回了几次包。
 *        某台明显偏少 → 那台掉包/没回，就是"顿挫"的来源。
 */
void Emm_ReplyCounts(uint8_t *out)
{
    uint8_t i;

    if (out == 0) {
        return;
    }
    for (i = 0U; i < EMM_COUNT; i++) {
        out[i] = (uint8_t)(s_rx_cnt[i] & 0xFFU);
    }
}
