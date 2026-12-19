#pragma once
/* Host-only replacement for STM32 type declarations. */
#include <stdint.h>
#include <stdbool.h>
#define __IO volatile
void can_SendCmd(volatile uint8_t *cmd, uint8_t len);
