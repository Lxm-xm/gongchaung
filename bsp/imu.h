/**
 * @file    imu.h
 * @brief   HWT101 单轴陀螺仪（USART6，115200）—— 只给底盘内部用
 *
 * ── 为什么要它 ────────────────────────────────────────────────────────
 *   走正方形的关键是"每次正好转 90°"。
 *   靠四个轮子的转速差算角度，误差会累积（轮径差 1% → 转 4 次就偏好几度），
 *   走几圈就歪成平行四边形。
 *
 *   陀螺仪直接测"转了多少度"，把转角误差压到 1° 以内。
 *
 * ── 注意 ──────────────────────────────────────────────────────────────
 *   本模块**不参与上下位机通信**：
 *     · 不新增任何帧类型
 *     · 不改 POSE 结构
 *     · 只在 odom.c 里替换 yaw 的来源
 */
#ifndef IMU_H
#define IMU_H

#include <stdint.h>
#include <stdbool.h>

/** @brief 初始化：启动 USART6 单字节中断接收 */
void Imu_Init(void);

/** @brief 收到一个字节（由 usart.c 的 HAL_UART_RxCpltCallback 调用） */
void Imu_OnRxByteFromIsr(void);

/** @brief 接收出错（ORE）时调用：清标志 + 重新武装，否则会永久收不到 */
void Imu_OnRxError(void);

/** @brief 每 20ms 调一次：角速度预测 + 角度帧修正 */
void Imu_Update(float dt_s);

/** @brief 当前航向角（度，[-180,180]，逆时针为正） */
float Imu_YawDeg(void);

/** @brief 数据是否可信（500ms 内收到过有效帧） */
bool Imu_Ok(void);

/**
 * @brief 把当前车头方向重新定义为 0°（不重启模块，只清零我们的累积值）
 * @note  用途：每次 START 新一轮时，让"当前朝向 = 0°"，
 *        这样不用断电重上电也能有干净的基准。
 */
void Imu_ResetYaw(void);

/**
 * @brief 临时诊断（调好后删掉）：
 *        0 = 一个字节都没收到 → 接线或插座 UART 不对
 *        1 = 正常
 *        2 = 有字节但帧全部校验失败 → 波特率不对
 */
uint8_t Imu_DebugState(void);

/** @brief 临时诊断：0x54 帧里 d0..d1 的原始值 */
int16_t Imu_RawD0(void);

/** @brief 临时诊断：0x54 帧里 d4..d5 的原始值（当前当作 yaw） */
int16_t Imu_RawD4(void);

/** @brief 临时诊断：把最近一帧 0x53 的 8 个数据字节拷出来（out 至少 8 字节） */
void Imu_GetGyroRaw(uint8_t *out);

#endif /* IMU_H */
