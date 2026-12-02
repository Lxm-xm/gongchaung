#ifndef EMM_V5_H
#define EMM_V5_H

#include <stdint.h>
#include <stdbool.h>

#define EMM_COUNT 4U

void    Emm_Init(void);
uint8_t Emm_Enable(uint8_t idx, bool en);
uint8_t Emm_SetSpeed(uint8_t idx, int16_t rpm);
uint8_t Emm_AllStop(void);
void    Emm_Poll(uint32_t now_ms);        /* 每 20ms 调一次 */
void    Emm_OnCanRx(uint32_t id, const uint8_t *d, uint8_t len);
int32_t Emm_PosTotal(uint8_t idx);        /* 解卷绕后的累计脉冲 */
uint8_t Emm_OnlineMask(void);             /* bit0..3 */

#endif