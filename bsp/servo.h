#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

/* ═══════════════════════════════════════════════════════════════════
 * 四路普通舵机（50Hz PWM）
 * ─────────────────────────────────────────────────────────────────
 *   SERVO_TRAY    物料台旋转   PA0 / TIM2_CH1
 *   SERVO_RADAR   雷达伸缩     PA1 / TIM2_CH2
 *   SERVO_GIMBAL  云台舵机     PB4 / TIM3_CH1
 *   SERVO_GRIP    夹取舵机     PB5 / TIM3_CH2
 *
 * TIM2 / TIM3 配置：PSC=83，ARR=19999
 *   84MHz ÷ 84 = 1MHz  →  1 个计数 = 1µs
 *   20000 × 1µs = 20ms →  50Hz
 *   所以 CCR 的数值直接就是脉宽的微秒数。
 *
 * ★TIM2 原来 ARR=1999（500Hz），2026-12-11 已改成 19999（50Hz）。
 * ═══════════════════════════════════════════════════════════════════ */

typedef enum {
    SERVO_TRAY = 0,     /* 物料台旋转   PA0 / TIM2_CH1 */
    SERVO_RADAR,        /* 雷达伸缩     PA1 / TIM2_CH2 */
    SERVO_GIMBAL,       /* 云台舵机     PB4 / TIM3_CH1 */
    SERVO_GRIP,         /* 夹取舵机     PB5 / TIM3_CH2 */
    SERVO_COUNT         /* = 4 */
} ServoId_t;

/**
 * @brief 初始化：先把 CCR 写成初始角度再启动 PWM
 * @note  必须先写 CCR 再启动，否则上电第一拍 CCR=0（0.5ms），
 *        舵机会先猛冲到一端再弹回来。
 */
void Servo_Init(void);

/**
 * @brief 每 20ms 调一次：把当前角度朝目标角度推进一小步（软启动）
 * @note  没有这一步，直接改 CCR 会让舵机"啪"一下跳过去，
 *        电流冲击大、负载上容易打滑/掉电复位。
 */
void Servo_Step(void);

/**
 * @brief 设定目标角度（度）
 * @note  会自动限幅到 s_cfg[] 里的安全行程，然后由 Servo_Step() 慢慢转过去。
 */
void Servo_SetTarget(ServoId_t id, float deg);

/**
 * @brief 立即到位（跳过插值）
 * @note  只用于初始化/单步标定，会让舵机突然受力。
 */
void Servo_SetNow(ServoId_t id, float deg);

float   Servo_GetAngle(ServoId_t id);    /* 当前角度（插值后的实际值） */
uint8_t Servo_IsSettled(ServoId_t id);   /* 1 = 已到达目标 */

/* 关闭全部 PWM（舵机失去保持力，会松手） */
void Servo_AllOff(void);

#endif /* SERVO_H */
