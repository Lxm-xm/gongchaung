#pragma once
#include <stdint.h>
#include <stdbool.h>

/* 0x88 的前 36 字节兼容原协议。每轴追加以下诊断数据。 */
#define CRANE_DIAG_BYTES 16U
enum {
    HOME_IDLE, HOME_WAIT, HOME_BUSY, HOME_DONE, HOME_FAILED, HOME_PROTECT,
    HOME_STUCK, HOME_TIMEOUT, HOME_LOST, HOME_ABORTED, HOME_REJECTED,
    HOME_NO_START, HOME_LINK_LOST, HOME_UNCONFIRMED
};
enum {
    PARAM_NONE, PARAM_PENDING, PARAM_OK, PARAM_BAD, PARAM_TIMEOUT,
    PARAM_VERIFY, PARAM_MATCH, PARAM_MISMATCH, PARAM_REJECTED, PARAM_SEND_ERR
};
void Crane_Init(void);
void Crane_Rx(uint8_t idx, uint8_t packet, const uint8_t *data, uint8_t len);
void Crane_Position(uint8_t idx, int32_t pos);
bool Crane_ReservePosition(uint8_t idx);
bool Crane_UsePollSlot(uint8_t idx);
void Crane_Service(uint32_t now, uint32_t pc_age);
bool Crane_Active(void);
void Crane_AbortAll(void);
void Crane_Diag(uint8_t idx, uint8_t *out);
