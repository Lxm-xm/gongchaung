/**
 * @file    emm_v5.c
 * @brief   张大头 Emm_V5 步进闭环驱动（CAN）—— 使能 / 调速 / 读位置
 *
 * ══════════════════════════════════════════════════════════════════════
 * 一、Emm_V5 的 CAN 报文怎么组
 * ══════════════════════════════════════════════════════════════════════
 *   手册里的"串口命令"是：地址 + 命令字节 + 参数... + 校验 0x6B
 *   走 CAN 时：
 *     1) 把第一个字节（地址）搬到 CAN 的扩展帧 ID 里：  ID = 地址 << 8
 *     2) 剩下的字节（命令 + 参数 + 0x6B）原样放进数据段
 *
 *   例子：让 1 号电机使能
 *     串口写法： 01 F3 AB 01 00 6B
 *     CAN  写法：ID = 0x0100，数据 = F3 AB 01 00 6B（5 字节）
 *
 *   所以本文件里所有 emm_send(node, body, len) 的 body 都是"不含地址"的。
 *
 * ══════════════════════════════════════════════════════════════════════
 * 二、编码器怎么读、为什么要"解卷绕"
 * ══════════════════════════════════════════════════════════════════════
 *   电机回的位置是"单圈内的值"：0 ~ 16383（有的固件是 ×4 = 0~65535）。
 *   轮子一转过一整圈，这个值就从 16383 跳回 0（或从 0 跳到 16383）。
 *
 *   如果我们直接用它算位移，每转一圈就会突然出现一个 -16383 的巨大跳变，
 *   里程计会瞬间"倒退"半米。
 *
 *   解法：只关心"相邻两次读数的差"，并且把差值限制在 ±半圈以内：
 *     差值 >  +半圈  → 说明是"从大跳到小"，实际转了 差值 - 全圈
 *     差值 <  -半圈  → 说明是"从小跳到大"，实际转了 差值 + 全圈
 *   这就是下面的 unwrap()。前提：两次读数之间轮子转过的角度必须小于半圈
 *   （50Hz 读一次、最高转速下也不会超，所以安全）。
 *
 * ══════════════════════════════════════════════════════════════════════
 * 三、轮询策略
 * ══════════════════════════════════════════════════════════════════════
 *   CAN 是"问一句答一句"，电机不会主动上报位置。
 *   所以 Emm_Poll() 每次被调用，都向四台各问一次位置。
 *   主循环 20ms 转一圈 → 每台 50Hz 更新、位置延迟 ≤20ms。
 */
#include "emm_v5.h"
#include "bsp_can.h"
#include <string.h>

/* ── 功能码（来自 Emm_V5 手册 Rev1.3） ── */
#define FC_ENABLE   0xF3U   /* 使能/失能 */
#define FC_SPEED    0xF6U   /* 速度模式 */
#define FC_STOP     0xFEU   /* 立即停止 */
#define FC_READ_POS 0x36U   /* 读位置（单圈） */
#define CHK         0x6BU   /* 固定校验字节 */

/* 一圈的脉冲数。
 * 编码器 16384 线，驱动器内部 4 倍频 → 16384 × 4 = 65536。
 * ★如果发现"转一圈位置只跳了 16384"，把这里改成 16384。 */
#define ENC_PER_REV 65536L

/* 四台电机的节点地址：0=左前 1=右前 2=左后 3=右后
 * ★这个顺序必须和 odom.c 里的麦轮公式一致，否则车会走成斜的。 */
static const uint8_t s_node[EMM_COUNT] = { 1U, 2U, 3U, 4U };

static int32_t  s_pos[EMM_COUNT];     /* 解卷绕后的累计脉冲（可正可负、可超过一圈） */
static int32_t  s_raw[EMM_COUNT];     /* 上一次收到的原始单圈值，用来算差值 */
static uint32_t s_last_rx[EMM_COUNT]; /* 上一次收到该台回包的时刻，用于判在线 */
static uint8_t  s_online;             /* bit0..3 在线位图，写进 POSE 的 enc_mask */

/**
 * @brief 组一个扩展帧发出去
 * @param node 电机地址（1~4；0 表示广播）
 * @param body 命令字节数组（不含地址、含末尾 0x6B）
 * @param len  body 长度
 * @return 0 成功，非 0 失败（CAN 邮箱满等）
 */
static uint8_t emm_send(uint8_t node, const uint8_t *body, uint8_t len)
{
    /* 地址左移 8 位放进扩展帧 ID，低 8 位是"包号"，Emm_V5 固定用 0 */
    return BspCan_SendExt(((uint32_t)node << 8), body, len);
}

/**
 * @brief 初始化
 * @note  把"最后收到回包的时刻"设成 2 秒前，
 *        这样上电后 enc_mask 一开始就是 0（全离线），
 *        等真的收到回包才会变成 1。
 *        如果设成 0，"0 - 0 < 200ms" 会让上电头 200ms 误报"全部在线"。
 */
void Emm_Init(void)
{
    uint8_t i;

    memset(s_pos, 0, sizeof(s_pos));
    memset(s_raw, 0, sizeof(s_raw));

    for (i = 0U; i < EMM_COUNT; i++) {
        s_last_rx[i] = HAL_GetTick() - 2000U;   /* 无符号回绕在这里正好是"2 秒前" */
    }
    s_online = 0U;
}

/**
 * @brief 使能 / 失能一台电机
 * @param idx 0~3
 * @param en  true=使能（电机上锁，可以接受速度命令），false=失能（可手动转）
 * @return 0 成功
 * @note  失能后电机不再保持力矩，推车时会很轻松 —— 调试里程计时有用。
 */
uint8_t Emm_Enable(uint8_t idx, bool en)
{
    uint8_t b[5];

    if (idx >= EMM_COUNT) return 1U;

    b[0] = FC_ENABLE;
    b[1] = 0xABU;                       /* 手册规定的固定字节 */
    b[2] = en ? 0x01U : 0x00U;          /* 01 = 使能，00 = 失能 */
    b[3] = 0x00U;                       /* 同步标志：0 = 立即执行 */
    b[4] = CHK;

    return emm_send(s_node[idx], b, 5U);
}

/**
 * @brief 速度模式：设定转速
 * @param idx 0~3
 * @param rpm 目标转速，正=正转，负=反转，0=停
 * @return 0 成功
 *
 * @note  方向约定：b[1]=0x00 为 CW（顺时针），0x01 为 CCW（逆时针）。
 *        "哪边算正转"取决于电机装在车的哪一侧、辊子怎么装。
 *        台架测试时如果某个轮子和别人反向，最简单的修法不是改这里，
 *        而是在 chassis 层加一张 invert 表 —— 让驱动层保持对称。
 *
 * @note  加速度档位 b[4]=200 是 0~255 的档位（不是 mm/s²）。
 *        太小会"一顿一顿"，太大起步会打滑。台架上试出来最合适的值。
 */
uint8_t Emm_SetSpeed(uint8_t idx, int16_t rpm)
{
    uint8_t  b[7];
    uint16_t mag;

    if (idx >= EMM_COUNT) return 1U;

    b[0] = FC_SPEED;
    b[1] = (rpm >= 0) ? 0x00U : 0x01U;  /* ★轮子装反就翻这一位 */
    /* 手册里速度是无符号 16 位 + 一个方向字节，所以要自己取绝对值。
     * 注意先转 int32 再取负：直接对 int16_t 的 -32768 取负会溢出。 */
    mag  = (rpm >= 0) ? (uint16_t)rpm : (uint16_t)(-(int32_t)rpm);
    b[2] = (uint8_t)(mag >> 8);         /* 高字节在前（手册规定，不是小端） */
    b[3] = (uint8_t)(mag & 0xFFU);
    b[4] = 200U;                        /* 加速度档位 */
    b[5] = 0x00U;                       /* 同步标志：0 = 立即执行 */
    b[6] = CHK;

    return emm_send(s_node[idx], b, 7U);
}

/**
 * @brief 全部立即停止（广播）
 * @note  地址 0 在 Emm_V5 里是广播地址，一条命令四台全停。
 *        急停用它：四台在同一个 CAN 帧里同时收到，不会出现"一台停了另一台还在转"。
 *        ★如果你的驱动器固件不支持广播，改成 for 循环逐台发即可。
 */
uint8_t Emm_AllStop(void)
{
    uint8_t b[4] = { FC_STOP, 0x98U, 0x00U, CHK };   /* 98 = 手册规定的固定字节 */

    return emm_send(0U, b, 4U);         /* 广播 */
}

/**
 * @brief 解卷绕：把"单圈值"的跳变折算成"真实转过的增量"
 * @param raw  本次收到的单圈值
 * @param last 上次收到的单圈值
 * @return 两次之间真实转过的脉冲数（可正可负，绝对值 < 半圈）
 */
static int32_t unwrap(int32_t raw, int32_t last)
{
    int32_t d = raw - last;

    if (d >  (ENC_PER_REV / 2)) d -= ENC_PER_REV;   /* 从大跳到小 → 其实是正转 */
    if (d < -(ENC_PER_REV / 2)) d += ENC_PER_REV;   /* 从小跳到大 → 其实是反转 */

    return d;
}

/**
 * @brief 周期任务：判在线 + 轮询四台位置
 * @param now_ms 当前毫秒（主循环传进来，避免函数内多次调 HAL_GetTick）
 * @note  主循环每 20ms 调一次。
 *
 * @note  ★这里改成"一次问完四台"。
 *        原先是"每 5ms 轮一台"，但本函数实际是 20ms 才被调用一次，
 *        于是每台要 80ms 才轮到一次（12.5Hz），位置延迟最多 80ms ——
 *        车以 400mm/s 跑时，80ms 就是 32mm 的定位滞后，太大。
 *        现在四台一起问：每台 50Hz、延迟 ≤20ms，
 *        CAN 负载只有 4 帧/20ms（1Mbps 下约 0.5%），完全无压力。
 */
void Emm_Poll(uint32_t now_ms)
{
    uint8_t b[2] = { FC_READ_POS, CHK };
    uint8_t i;

    /* ① 在线判定：200ms 内收到过回包就算在线。
     *    200ms = 10 个轮询周期，容忍偶尔丢一两帧 CAN。 */
    s_online = 0U;
    for (i = 0U; i < EMM_COUNT; i++) {
        if ((now_ms - s_last_rx[i]) < 200U) {
            s_online |= (uint8_t)(1U << i);
        }
    }

    /* ② 四台各问一次位置（回包在中断里进队列，由 Emm_OnCanRx 解析） */
    for (i = 0U; i < EMM_COUNT; i++) {
        (void)emm_send(s_node[i], b, 2U);
    }
}

/**
 * @brief 处理一条 CAN 收包（由 BspCan_Poll 派发过来）
 * @param id  扩展帧 ID（低 8 位是包号，高 8 位是地址）
 * @param d   数据段
 * @param len 数据长度
 *
 * 位置回包格式（7 字节）：
 *   d[0] = 0x36        功能码
 *   d[1] = 符号        0 = 正，1 = 负
 *   d[2..5] = 位置值   大端 32 位
 *   d[6] = 0x6B        校验
 *
 * @note  目前只处理"位置回包"。使能/调速的回包（如果有）不解析，
 *        所以 s_last_rx 只会在收到位置回包时刷新 —— 这正好，
 *        因为 Emm_Poll 每 20ms 就会问一次位置。
 */
void Emm_OnCanRx(uint32_t id, const uint8_t *d, uint8_t len)
{
    uint8_t  node = (uint8_t)((id >> 8) & 0xFFU);   /* 从 ID 里取回地址 */
    uint8_t  idx;
    uint32_t v;
    int32_t  raw;

    /* ① 是我们要管的四台之一吗（地址 0 的广播回包会被忽略） */
    for (idx = 0U; idx < EMM_COUNT; idx++) {
        if (s_node[idx] == node) break;
    }
    if (idx >= EMM_COUNT) return;

    /* ② 长度和功能码都得对，否则可能是别的报文（或半截帧） */
    if (len < 7U) return;
    if (d[0] != FC_READ_POS) return;

    /* ③ 刷新在线时刻 */
    s_last_rx[idx] = HAL_GetTick();

    /* ④ 大端拼出 32 位位置值，再按符号字节决定正负 */
    v   = ((uint32_t)d[2] << 24) | ((uint32_t)d[3] << 16) |
          ((uint32_t)d[4] << 8)  |  (uint32_t)d[5];
    raw = (d[1] != 0U) ? -(int32_t)v : (int32_t)v;

    /* ⑤ 解卷绕后累加。s_raw 存的是"上一次的原始值"，供下次算差值 */
    s_pos[idx] += unwrap(raw, s_raw[idx]);
    s_raw[idx]  = raw;
}

/**
 * @brief 取某台电机解卷绕后的累计脉冲（里程计用）
 * @note  这个值可以远远超过一圈（比如连续正转 10 圈 = 655360），
 *        正是 odom.c 需要的"连续位移量"。
 */
int32_t Emm_PosTotal(uint8_t idx)
{
    return (idx < EMM_COUNT) ? s_pos[idx] : 0;
}

/**
 * @brief 取在线位图（bit0=左前 ... bit3=右后）
 * @note  0x0F = 四台都在线；写进 POSE 的 enc_mask，
 *        上位机据此判断"这个位姿可不可信"。
 */
uint8_t Emm_OnlineMask(void)
{
    return s_online;
}
