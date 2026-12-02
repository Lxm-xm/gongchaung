/**
 * @file    link_test.h
 * @brief   USART1 通信链路的"最小闭环"验收程序
 *
 * ── 这一轮只做三件事，故意不做业务 ────────────────────────────────────
 *   1) 把串口收到的字节喂给拆帧状态机
 *   2) 收到一帧合法数据 → 回一个 ACK
 *   3) 每 500ms 主动发一次心跳
 *
 * ── 为什么先做这么少 ──────────────────────────────────────────────────
 *   故障隔离。如果一上来就写"解析航点→启动任务→电机转"，
 *   链路不通时你有 5 个可能原因（串口/波特率/CRC/解析/业务），要试一天。
 *   只回 ACK，可能原因只剩 3 个，而且有明确判据：
 *     发对帧不回 → 串口或波特率问题
 *     发错帧也回 → CRC 没生效（范围算错）
 *     两个都对   → 协议层可信，可以往上加业务
 */
#ifndef LINK_TEST_H
#define LINK_TEST_H

#include <stdint.h>
#include <stdbool.h>

/* ★注意：不要把 static 函数声明放到头文件里。
 *   static 的含义是"只在本 .c 内可见"，写进头文件后，
 *   每个 include 它的 .c 都会得到一份"已声明但从未定义"的函数，
 *   GCC 会报 -Wunused-function（7 个警告就是这么来的）。
 *   这些 handle_xxx / send_xxx 只服务 link_test.c 内部，
 *   在 .c 里按"先定义后使用"或文件顶部前向声明即可。 */

void LinkTest_Init(void);
void LinkTest_Step(void);

#endif /* LINK_TEST_H */
