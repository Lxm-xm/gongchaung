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

/* ── 原工程的电机接口（内部转调官方 Emm_V5_xxx） ── */
void    Emm_Init(void);
uint8_t Emm_Enable(uint8_t idx, bool en);
uint8_t Emm_SetSpeed(uint8_t idx, int16_t rpm);
uint8_t Emm_AllStop(void);
void    Emm_Poll(uint32_t now_ms);                        /* 每 20ms 调一次 */
void    Emm_OnCanRx(uint32_t id, const uint8_t *d, uint8_t len);
int32_t Emm_PosTotal(uint8_t idx);                        /* 解卷绕后的累计脉冲 */
uint8_t Emm_OnlineMask(void);                             /* bit0..3 在线位图 */

#endif
