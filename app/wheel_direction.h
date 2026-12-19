#ifndef WHEEL_DIRECTION_H
#define WHEEL_DIRECTION_H

#include "emm_v5_wrap.h"

/* 仅用于底盘。电机转速与编码器增量共用同一组安装方向。
 * 顺序为左前、右前、左后、右后，分别对应 CAN 地址 4、3、2、1。
 * 地址 1、3 的电机在右侧，直行时仍按负转速下发。 */
static inline int Wheel_Inverted(uint8_t index)
{
    static const uint8_t s_invert[EMM_COUNT] = { 0U, 1U, 0U, 1U };
    return s_invert[index] != 0U;
}

#endif
