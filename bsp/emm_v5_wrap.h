/**
 * @file    emm_v5_wrap.h
 * @brief   官方 Emm_V5 驱动的适配层
 *
 * 官方 Emm_V5.c/h 用的是「节点地址」这套原始 API（Emm_V5_En_Control 等），
 * 而且不提供位置追踪 / 在线检测。本适配层把官方 API 包装成原工程那套
 * 简单接口（下标 0~3 + 位置 + 在线位图），让 chassis / odom / link_test 不用改。
 */
#ifndef EMM_V5_WRAP_H
#define EMM_V5_WRAP_H

#include <stdint.h>
#include <stdbool.h>

/* 电机数量（官方头文件没有，原工程自己用） */
#define EMM_COUNT 4U

/* 速度命令里的加速度参数（Emm_V5 的 acc，0 = 直接启动）。
 * 200 是实测好用的值：起步不猛冲、也不至于太肉。 */
/* 速度命令里的加速度档位（Emm 固件 F6 命令的第 5 字节，uint8_t，0-255）
 * ★手册 5.3.7 公式：每 1RPM 的加减速时间 = (256 - acc) × 50us
 *     acc=0   → 不用曲线，直接启动
 *     acc=200 → (256-200)×50us = 2.8ms/RPM  → 0→84RPM 约 235ms
 *     acc=240 → 0.8ms/RPM                   → 0→84RPM 约 67ms
 *     acc=255 → 0.05ms/RPM                  → 基本就是瞬间
 *   acc 越大加速越快。超过 255 会溢出（uint8_t），注意别写错。 */
#define EMM_ACC   240U

/* ── 原工程的电机接口（内部转调官方 Emm_V5_xxx） ── */
void    Emm_Init(void);
uint8_t Emm_Enable(uint8_t idx, bool en);
uint8_t Emm_SetSpeed(uint8_t idx, int16_t rpm);
/* 多机同步：先用 Emm_SetSpeedSync 下发（只缓存不执行），
 * 再调 Emm_TriggerSync 广播触发，四台同时开始转。 */
uint8_t Emm_SetSpeedSync(uint8_t idx, int16_t rpm);
void    Emm_TriggerSync(void);
uint8_t Emm_AllStop(void);
void    Emm_Poll(uint32_t now_ms);                        /* 每 20ms 调一次 */
void    Emm_OnCanRx(uint32_t id, const uint8_t *d, uint8_t len);
int32_t Emm_PosTotal(uint8_t idx);                        /* 解卷绕后的累计脉冲 */
uint8_t Emm_OnlineMask(void);                             /* bit0..3 在线位图 */

/** 最近一次发送结果：0=成功 1=因邮箱满被丢弃（上层据此决定要不要下一拍补发） */
uint8_t Emm_LastSendFailed(void);

/** 读四台回包次数（诊断用，out 至少 4 字节，低 8 位） */
void    Emm_ReplyCounts(uint8_t *out);

#endif
