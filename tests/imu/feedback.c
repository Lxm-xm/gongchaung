/* Host only: cc -std=c11 -Itests/imu -Ibsp tests/imu/feedback.c bsp/imu.c -o /tmp/imu-test && /tmp/imu-test */
#include "imu.h"
#include "main.h"
#include "usart.h"
#include <assert.h>

static uint32_t now;
static uint8_t *rx;
static TestRegisters regs;
TestUart huart6 = { &regs };

uint32_t HAL_GetTick(void) { return now; }

int HAL_UART_Receive_IT(TestUart *uart, uint8_t *byte, uint16_t count)
{
    assert(uart == &huart6 && count == 1);
    rx = byte;
    return 0;
}

int main(void)
{
    uint8_t frame[] = {0x55, 0x53, 0, 0, 0, 0, 0, 0, 0, 0, 0xa8};
    Imu_Init();
    assert(!Imu_Ok() && Imu_DebugState() == 0);
    *rx = 0;
    Imu_OnRxByteFromIsr();
    assert(!Imu_Ok() && Imu_DebugState() == 2);

    Imu_Init();
    for (unsigned i = 0; i < 512; ++i) {
        now += 10;
        for (unsigned j = 0; j < sizeof(frame); ++j) {
            *rx = frame[j];
            Imu_OnRxByteFromIsr();
        }
        assert(Imu_Ok() && Imu_DebugState() == 1);
    }
    now += 500;
    assert(!Imu_Ok() && Imu_DebugState() == 2);
    return 0;
}
