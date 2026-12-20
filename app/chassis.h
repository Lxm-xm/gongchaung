/**
 * @file    chassis.h
 * @brief   底盘运动控制：把"目标点"变成"四个轮子的转速"
 *
 * ── 它在整条链路里的位置 ──────────────────────────────────────────────
 *   上位机 0x11 航点 → nav 队列 → 【chassis】 → Emm_SetSpeed ×4 → CAN → 电机
 *                                    ↑
 *                          每 20ms 调一次 Chassis_Update()
 *
 * ── 只用两件事就能让车动 ──────────────────────────────────────────────
 *   1) Chassis_Update()：跟随 nav 队列里的当前航点
 *   2) Chassis_MoveBy()：按车体偏移（视觉对位）走一小段
 *
 * ── 控制思路（麦轮专用，比差速车简单） ────────────────────────────────
 *   位置误差 → 想要的"世界系速度" → 转到车体系 → 麦轮逆解 → 四轮 rpm
 *   朝向单独用航向环控制（车头可以朝任意方向横着走，这是麦轮的优势）
 */
#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>
#include <stdbool.h>

#ifndef CHASSIS_VMAX_MMPS
#define CHASSIS_VMAX_MMPS 600
#endif

/** 事件回调：由上层（link_test）注册，用来把事件包成 0x81 发给上位机 */
typedef void (*chassis_evt_cb_t)(uint8_t evt, uint8_t arg1, uint8_t arg2);

void Chassis_Init(void);                                   /* 使能四台电机 + 清状态 */
void Chassis_SetEventCallback(chassis_evt_cb_t cb);

void Chassis_Update(void);        /* 每 20ms，仅在任务 RUN 时调用 */
void Chassis_Stop(void);          /* 停车（带锁存，重复调用不会刷 CAN） */

bool Chassis_IsStill(void);       /* 四个轮子的当前指令转速是否都为 0 */

/**
 * @brief 在"车体系"里平移一段距离（用于 0x15 视觉对位）
 * @param dx_mm  车体右向（正为右）
 * @param dy_mm  车体前向（正为前）
 * @note  不阻塞：设定目标后就返回，由 Chassis_Update() 慢慢走过去，
 *        到位后自动发 EVT_VISION_DONE。
 */
void Chassis_MoveBy(int16_t dx_mm, int16_t dy_mm);

/**
 * @brief 读"上一次真正下发给某台电机的转速"（RPM）
 * @param idx 0=左前 1=右前 2=左后 3=右后
 * @note  调试用：能看到底盘到底有没有在发速度指令。
 *        一直是 0 就说明问题在底盘逻辑，不是电机。
 */
int16_t Chassis_LastRpm(uint8_t idx);

#endif /* CHASSIS_H */
