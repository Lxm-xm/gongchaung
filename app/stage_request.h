#ifndef STAGE_REQUEST_H
#define STAGE_REQUEST_H

#include "frame.h"
#include <stdbool.h>
#include <string.h>

/* 只用于 0x11。保留最近一次成功请求，队列消耗或被清空不代表可重新执行。 */
typedef struct {
    bool valid;
    uint16_t seq;
    uint16_t len;
    uint8_t payload[sizeof(frame_stage_hdr_t) + 8U * sizeof(frame_wp_t)];
} StageReceipt;

static inline uint8_t StageRequest_Apply(StageReceipt *last, uint16_t seq,
    const uint8_t *payload, uint16_t len,
    uint8_t (*apply)(const uint8_t *, uint16_t))
{
    if (len < sizeof(frame_stage_hdr_t) || len > sizeof last->payload) return 2U;
    if (last->valid) {
        uint16_t delta = (uint16_t)(seq - last->seq);
        if (delta == 0U) {
            /* 原样重发只重回 ACK；同序号不同内容拒绝。 */
            return (len == last->len && memcmp(last->payload, payload, len) == 0) ? 0U : 2U;
        }
        if (delta >= 0x8000U) return 2U;
    }
    uint8_t result = apply(payload, len);
    if (result == 0U) {
        last->valid = true;
        last->seq = seq;
        last->len = len;
        memcpy(last->payload, payload, len);
    }
    return result;
}
#endif
