#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "main.h"
#include <stdint.h>

typedef void (*bsp_can_rx_cb_t)(uint32_t id, const uint8_t *data, uint8_t len);

void    BspCan_Init(void);
uint8_t BspCan_SendExt(uint32_t ext_id, const uint8_t *data, uint8_t len); /* 0=成功 */
/* 多包之间等邮箱排空。超时必须停止发送后续分包。 */
uint8_t BspCan_WaitTxIdle(uint32_t timeout_ms);
void    BspCan_Poll(void);                       /* 任务里调 */
void    BspCan_SetRxCallback(bsp_can_rx_cb_t cb);
void    BspCan_OnRxIsr(void);                    /* HAL 回调里调 */

typedef struct {
    uint32_t tx_fail, rx_raw;
    uint8_t tec, rec, lec, flags;  /* ESR 的 EWGF / EPVF / BOFF 为 flags 低三位 */
    uint8_t free_mailboxes, init_errors;
} bsp_can_diag_t;

void BspCan_Diag(bsp_can_diag_t *diag);

#endif
