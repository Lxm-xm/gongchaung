#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "main.h"
#include <stdint.h>

typedef void (*bsp_can_rx_cb_t)(uint32_t id, const uint8_t *data, uint8_t len);

void    BspCan_Init(void);
uint8_t BspCan_SendExt(uint32_t ext_id, const uint8_t *data, uint8_t len); /* 0=成功 */
void    BspCan_Poll(void);                       /* 任务里调 */
void    BspCan_SetRxCallback(bsp_can_rx_cb_t cb);
void    BspCan_OnRxIsr(void);                    /* HAL 回调里调 */

/**
 * @brief 读 CAN 诊断计数（判断"顿挫是不是总线误码/发不出去"）
 * @param tec     发送错误计数（CAN 控制器自动累加，正常应该很小）
 * @param rec     接收错误计数
 * @param lec     最近一次错误类型（0=无错 1=填充 2=格式 3=应答 4=位1 5=位0 6=CRC）
 * @param tx_fail 发送超时被丢弃的次数
 */
void    BspCan_Diag(uint8_t *tec, uint8_t *rec, uint8_t *lec, uint32_t *tx_fail);

#endif