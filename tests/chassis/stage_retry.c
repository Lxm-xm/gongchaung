/* gcc -std=c11 -Wall -Iapp -Ilink tests/chassis/stage_retry.c app/nav.c -o /tmp/stage-retry */
#include "stage_request.h"
#include "nav.h"
#include <assert.h>
#include <stdio.h>

static unsigned calls;
static uint8_t enqueue(const uint8_t *data, uint16_t len)
{
    (void)len;
    ++calls;
    if (!data[0]) return 1U;
    NavPoint_t points[] = {{.x_mm=100}, {.x_mm=200}};
    return Nav_ReplaceStage(data[0], points, 2);
}

int main(void)
{
    StageReceipt last = {0};
    uint8_t p[sizeof(frame_stage_hdr_t)+2*sizeof(frame_wp_t)] = {3};
    Nav_Init();
    assert(StageRequest_Apply(&last, 65535, p, sizeof p, enqueue) == 0);
    assert(Nav_Advance() && Nav_Count() == 1);
    assert(StageRequest_Apply(&last, 65535, p, sizeof p, enqueue) == 0);
    assert(calls == 1 && Nav_Count() == 1);
    assert(Nav_Advance() && Nav_Empty());
    assert(StageRequest_Apply(&last, 65535, p, sizeof p, enqueue) == 0);
    assert(calls == 1 && Nav_Empty());
    p[0] = 4;
    assert(StageRequest_Apply(&last, 65535, p, sizeof p, enqueue) != 0);
    assert(Nav_Empty());
    p[0] = 0;
    assert(StageRequest_Apply(&last, 0, p, sizeof p, enqueue) == 1);
    p[0] = 4;
    assert(StageRequest_Apply(&last, 0, p, sizeof p, enqueue) == 0);
    Nav_Clear();
    assert(StageRequest_Apply(&last, 65535, p, sizeof p, enqueue) != 0);
    assert(Nav_Empty() && calls == 3);
    last.valid = false;
    assert(StageRequest_Apply(&last, 0, p, sizeof p, enqueue) == 0);
    assert(calls == 4 && Nav_Count() == 2);
    puts("PASS: duplicate during/after execution, conflict, rejection, wrap, stale and new mission");
}
