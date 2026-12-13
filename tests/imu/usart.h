#pragma once
#include <stdint.h>

typedef struct { uint32_t SR, DR; } TestRegisters;
typedef struct { TestRegisters *Instance; } TestUart;
extern TestUart huart6;
int HAL_UART_Receive_IT(TestUart *uart, uint8_t *byte, uint16_t count);
