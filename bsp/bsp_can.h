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

#endif