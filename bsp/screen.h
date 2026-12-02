#ifndef SCREEN_H
#define SCREEN_H

#include <stdint.h>
#include <stdbool.h>

void Screen_Init(void);
void Screen_Poll(void);                    /* 每 20ms 调一次 */

/* 原始指令（自动补 FF FF FF 结尾） */
void Screen_SendCmd(const char *cmd);

/* 语义化接口 */
void Screen_SetText(const char *widget, const char *text);
void Screen_SetNum(const char *widget, int32_t value);

/* 业务接口：内部带 dirty 判断，重复调用不会重复发 */
void Screen_SetState(const char *state_text);
void Screen_SetStage(uint8_t stage);
void Screen_SetCounts(uint8_t grabbed, uint8_t placed);
void Screen_SetTaskCode(const char *code);
void Screen_SetHint(const char *hint);

#endif