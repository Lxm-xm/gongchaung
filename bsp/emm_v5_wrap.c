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
#include "Emm_V5.h"     /* 官方 API */
#include "bsp_can.h"    /* BspCan_SendExt */
#include <string.h>

/* 节点地址：下标 0=左前 1=右前 2=左后 3=右后（和官方电机拨码一致） */
static const uint8_t s_node[EMM_COUNT] = { 1U, 2U, 3U, 4U };

/* ── can_SendCmd：官方命令最终都调这里 ── */
void can_SendCmd(volatile uint8_t *cmd, uint8_t len)
{
    uint8_t addr = cmd[0];
    BspCan_SendExt(((uint32_t)addr << 8), (const uint8_t *)&cmd[1], (uint8_t)(len - 1U));
}

/* ── 位置追踪（官方 API 只负责发「读位置」请求，回包解析得自己实现） ── */
#define ENC_PER_REV 65536L

static int32_t  s_pos[EMM_COUNT];     /* 解卷绕后的累计脉冲 */
static int32_t  s_raw[EMM_COUNT];     /* 上一次的原始单圈值 */
static uint32_t s_last_rx[EMM_COUNT]; /* 最近一次收到回包的时刻 */
static uint8_t  s_online;             /* bit0..3 在线位图 */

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
    for (i = 0U; i < EMM_COUNT; i++) {
        /* 标成"2 秒前"，避免上电头 200ms 误报"全部在线" */
        s_last_rx[i] = HAL_GetTick() - 2000U;
    }
    s_online = 0U;
}

uint8_t Emm_Enable(uint8_t idx, bool en)
{
    if (idx >= EMM_COUNT) return 1U;
    Emm_V5_En_Control(s_node[idx], en, false);   /* snF=false：不启用多机同步 */
    return 0U;
}

uint8_t Emm_SetSpeed(uint8_t idx, int16_t rpm)
{
    uint8_t  dir;
    uint16_t vel;

    if (idx >= EMM_COUNT) return 1U;

    /* 官方 Vel_Control：dir=0 CW / 1 CCW，vel 为无符号 0~5000RPM */
    dir = (rpm >= 0) ? 0U : 1U;
    vel = (rpm >= 0) ? (uint16_t)rpm : (uint16_t)(-(int32_t)rpm);
    Emm_V5_Vel_Control(s_node[idx], dir, vel, 200U, false);
    return 0U;
}

uint8_t Emm_AllStop(void)
{
    Emm_V5_Stop_Now(0U, false);   /* 地址 0 = 广播，四台一起停 */
    return 0U;
}

void Emm_Poll(uint32_t now_ms)
{
    uint8_t i;

    /* ① 在线判定：200ms 内收到过回包就算在线 */
    s_online = 0U;
    for (i = 0U; i < EMM_COUNT; i++) {
        if ((now_ms - s_last_rx[i]) < 200U) {
            s_online |= (uint8_t)(1U << i);
        }
    }

    /* ② ★改成轮转查询：每 20ms 只问一台，4 台 80ms 轮一圈。
     * 原来 for 循环一口气连发 4 条，而 STM32 CAN 只有 3 个发送邮箱；
     * 第 3、4 条常因邮箱满被 BspCan_SendExt 超时丢弃 —— 表现为固定
     * 排在后面的两台电机收不到查询、不回包、被判离线（enc_mask 缺位）。
     * 轮转后每次只发 1 条，邮箱永远有空位；200ms 在线窗口内每台被查
     * 2~3 次，即便偶尔丢一帧也足够刷新在线时刻。 */
    {
        static uint8_t s_poll_idx = 0U;
        Emm_V5_Read_Sys_Params(s_node[s_poll_idx], S_CPOS);
        s_poll_idx++;
        if (s_poll_idx >= EMM_COUNT) s_poll_idx = 0U;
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

    /* 是我们要管的四台之一吗 */
    for (idx = 0U; idx < EMM_COUNT; idx++) {
        if (s_node[idx] == node) break;
    }
    if (idx >= EMM_COUNT) return;

    s_last_rx[idx] = HAL_GetTick();

    /* 位置值大端 32 位，d[1] 是符号 */
    v   = ((uint32_t)d[2] << 24) | ((uint32_t)d[3] << 16) |
          ((uint32_t)d[4] << 8)  |  (uint32_t)d[5];
    raw = (d[1] != 0U) ? -(int32_t)v : (int32_t)v;

    s_pos[idx] += unwrap(raw, s_raw[idx]);
    s_raw[idx]  = raw;
}

int32_t Emm_PosTotal(uint8_t idx)
{
    return (idx < EMM_COUNT) ? s_pos[idx] : 0;
}

uint8_t Emm_OnlineMask(void)
{
    return s_online;
}
