/**
 * @file    servo.c
 * @brief   四路普通舵机驱动（物料台/雷达/云台/夹取，均为 50Hz PWM）
 *
 * ── 硬件 ─────────────────────────────────────────────────────────
 *   物料台：PA0 / TIM2_CH1       雷达：PA1 / TIM2_CH2
 *   云台  ：PB4 / TIM3_CH1       夹取：PB5 / TIM3_CH2
 *   TIM2/3：PSC=83，ARR=19999 → 1MHz 计数、50Hz、CCR 即微秒数
 *
 * ── 设计要点 ─────────────────────────────────────────────────────
 *   ① 软启动：目标角度不是"一步到位"，而是每 20ms 走 rate_dps×0.02 度。
 *      直接跳变会让舵机瞬间吃大电流（可能把 MCU 拉复位）、
 *      夹爪还会"啪"一下把物料撞飞。
 *   ② 安全限幅：每路都有 min_deg/max_deg，超出行程的指令会被夹住，
 *      防止把结构顶坏。
 *   ③ 上电姿势：先写 CCR 再启动 PWM，避免第一拍 CCR=0 造成猛冲。
 */

#include "servo.h"
#include "tim.h"        /* htim2 / htim3 */
#include <math.h>

/* 调用周期（Servo_Step 每 20ms 调一次）*/
#define SERVO_DT_S      0.02f

/* ══════════════════════════════════════════════════════════════════
 * 标定表：★下面这些数必须实测后改
 * ══════════════════════════════════════════════════════════════════
 *   min_deg / max_deg ：机械允许的转动范围（撞到就收窄）
 *   min_us  / max_us  ：对应两个极限的脉宽，先给保守值 600/2400
 *   dir               ：+1 或 -1，装反了填 -1
 *   rate_dps          ：最大角速度（°/s）
 *   home_deg          ：上电停在哪
 *
 * 标定方法：
 *   1) Servo_SetNow(id, 0) 和 180 -> 看方向对不对、会不会撞
 *   2) 撞到就把 min_deg/max_deg 收窄
 *   3) 夹爪：慢慢减小"夹紧角"直到夹住但不打滑；★不要顶死，
 *      顶死会持续堵转、嗡嗡响、发热烧齿轮
 */
typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t ch;
    float    min_deg;
    float    max_deg;
    float    min_us;
    float    max_us;
    int8_t   dir;
    float    rate_dps;
    float    home_deg;
} servo_cfg_t;

static const servo_cfg_t s_cfg[SERVO_COUNT] = {
    /* ── 物料台旋转（PA0 / TIM2_CH1）：要转到几个固定料位，行程大、速度中等 ── */
    /* htim     ch              min_deg  max_deg  min_us max_us  dir  rate  home */
    { &htim2, TIM_CHANNEL_1,     0.0f,   270.0f,   500,  2500,   +1,  120,  200.0f },

    /* ── 雷达伸缩（PA1 / TIM2_CH2）：伸出/收回，两个位置为主 ── */
    { &htim2, TIM_CHANNEL_2,     0.0f,   270.0f,   500,  2500,   +1,  120,   0.0f },

    /* ── 云台舵机（PB4 / TIM3_CH1）：转动瞄准 ── */
    { &htim3, TIM_CHANNEL_1,     0.0f,   270.0f,   500,  2500,   +1,  120,  150.0f },

    /* ── 夹取舵机（PB5 / TIM3_CH2）：行程小、速度慢（快速闭合会撞飞物料） ── */
    { &htim3, TIM_CHANNEL_2,    20.0f,  100.0f,   600,  2400,   +1,   60,  35.0f },
};

static float   s_cur[SERVO_COUNT];      /* 当前角度（插值后的值） */
static float   s_tgt[SERVO_COUNT];      /* 目标角度 */
static uint8_t s_ok[SERVO_COUNT];       /* 1 = 这一路 PWM 已启动 */

/* ── 角度 → 脉宽(µs) → CCR ── */
static uint16_t deg_to_ccr(uint8_t i, float deg)
{
    const servo_cfg_t *c = &s_cfg[i];
    float span_deg = c->max_deg - c->min_deg;
    float span_us  = c->max_us  - c->min_us;
    float us;

    if (deg < c->min_deg) {
        deg = c->min_deg;
    }
    if (deg > c->max_deg) {
        deg = c->max_deg;
    }

    if (span_deg <= 0.0f) {
        return (uint16_t)((c->min_us + c->max_us) * 0.5f);
    }

    us = c->min_us + (deg - c->min_deg) * span_us / span_deg;

    if (c->dir < 0) {                   /* 装反的舵机：脉宽方向翻过来 */
        us = (c->min_us + c->max_us) - us;
    }
    return (uint16_t)(us + 0.5f);
}

static void servo_write(uint8_t i, float deg)
{
    __HAL_TIM_SET_COMPARE(s_cfg[i].htim, s_cfg[i].ch, deg_to_ccr(i, deg));
}

void Servo_Init(void)
{
    uint8_t i;

    for (i = 0U; i < SERVO_COUNT; i++) {
        s_cur[i] = s_cfg[i].home_deg;
        s_tgt[i] = s_cfg[i].home_deg;

        /* ★先写 CCR 再启动 PWM，避免上电第一拍 CCR=0（0.5ms）导致猛冲 */
        servo_write(i, s_cur[i]);

        /* TIM3 的两个通道在 MX_TIM3_Init() 里已经启动过了，
         * 这里再调一次会返回 HAL_ERROR（状态不是 READY），不影响使用。 */
        (void)HAL_TIM_PWM_Start(s_cfg[i].htim, s_cfg[i].ch);
        s_ok[i] = 1U;
    }
}

void Servo_Step(void)
{
    uint8_t i;

    for (i = 0U; i < SERVO_COUNT; i++) {
        float step_max;
        float diff;

        if (s_ok[i] == 0U) {
            continue;
        }

        step_max = s_cfg[i].rate_dps * SERVO_DT_S;   /* 这一拍最多走多少度 */
        diff     = s_tgt[i] - s_cur[i];

        if (diff >  step_max) diff =  step_max;
        if (diff < -step_max) diff = -step_max;

        if (fabsf(diff) > 0.01f) {
            s_cur[i] += diff;
            servo_write(i, s_cur[i]);
        }
    }
}

void Servo_SetTarget(ServoId_t id, float deg)
{
    if (id >= SERVO_COUNT) {
        return;
    }
    if (deg < s_cfg[id].min_deg) {
        deg = s_cfg[id].min_deg;
    }
    if (deg > s_cfg[id].max_deg) {
        deg = s_cfg[id].max_deg;
    }
    s_tgt[id] = deg;
}

void Servo_SetNow(ServoId_t id, float deg)
{
    if (id >= SERVO_COUNT) {
        return;
    }
    if (deg < s_cfg[id].min_deg) {
        deg = s_cfg[id].min_deg;
    }
    if (deg > s_cfg[id].max_deg) {
        deg = s_cfg[id].max_deg;
    }
    s_tgt[id] = deg;
    s_cur[id] = deg;
    servo_write(id, deg);
}

float Servo_GetAngle(ServoId_t id)
{
    return (id < SERVO_COUNT) ? s_cur[id] : 0.0f;
}

uint8_t Servo_IsSettled(ServoId_t id)
{
    if (id >= SERVO_COUNT) {
        return 1U;
    }
    return (fabsf(s_tgt[id] - s_cur[id]) < 0.5f) ? 1U : 0U;
}

void Servo_AllOff(void)
{
    uint8_t i;

    for (i = 0U; i < SERVO_COUNT; i++) {
        (void)HAL_TIM_PWM_Stop(s_cfg[i].htim, s_cfg[i].ch);
        s_ok[i] = 0U;
    }
}
