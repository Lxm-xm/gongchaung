/**
 * @file    emm_v5_wrap.h
 * @brief   官方 Emm_V5 驱动的适配层
 *
 * 官方 Emm_V5.c/h 用的是「节点地址」这套原始 API（Emm_V5_En_Control 等），
 * 而且不提供位置追踪 / 在线检测。本适配层把官方 API 包装成原工程那套
 * 简单接口（下标 0~3 + 位置 + 在线位图），让 chassis / odom / link_test 不用改。
 */
#ifndef EMM_V5_WRAP_H
#define EMM_V5_WRAP_H

#include <stdint.h>
#include <stdbool.h>

/* 电机数量（官方头文件没有，原工程自己用）
 * 0~3 = 底盘四轮；4~5 = 塔吊（上下伸缩 / 前后伸缩） */
#define EMM_COUNT       4U
#define EMM_NODE_TOTAL  6U

/* 塔吊两个轴的索引（对应节点地址 5、6） */
#define EMM_CRANE_LIFT  4U      /* 上下伸缩：节点地址 5 */
#define EMM_CRANE_EXT   5U      /* 前后伸缩：节点地址 6 */

/* 速度命令里的加速度参数（Emm_V5 的 acc，0 = 直接启动）。
 * 200 是实测好用的值：起步不猛冲、也不至于太肉。 */
/* 速度命令里的加速度档位（Emm 固件 F6 命令的第 5 字节，uint8_t，0-255）
 * ★手册 5.3.7 公式：每 1RPM 的加减速时间 = (256 - acc) × 50us
 *     acc=0   → 不用曲线，直接启动
 *     acc=200 → (256-200)×50us = 2.8ms/RPM  → 0→84RPM 约 235ms
 *     acc=240 → 0.8ms/RPM                   → 0→84RPM 约 67ms
 *     acc=255 → 0.05ms/RPM                  → 基本就是瞬间
 *   acc 越大加速越快。超过 255 会溢出（uint8_t），注意别写错。 */
#define EMM_ACC   190U

/* ── 原工程的电机接口（内部转调官方 Emm_V5_xxx） ── */
uint8_t Emm_Node(uint8_t idx);
void    Emm_Init(void);
uint8_t Emm_Enable(uint8_t idx, bool en);
uint8_t Emm_SetSpeed(uint8_t idx, int16_t rpm);
/* 多机同步：先用 Emm_SetSpeedSync 下发（只缓存不执行），
 * 再调 Emm_TriggerSync 广播触发，四台同时开始转。 */
uint8_t Emm_SetSpeedSync(uint8_t idx, int16_t rpm);
void    Emm_TriggerSync(void);
uint8_t Emm_AllStop(void);
void    Emm_Poll(uint32_t now_ms);                        /* 每 20ms 调一次 */
void    Emm_OnCanRx(uint32_t id, const uint8_t *d, uint8_t len);
int32_t Emm_PosTotal(uint8_t idx);                        /* 解卷绕后的累计脉冲 */
uint8_t Emm_OnlineMask(void);                             /* bit0..3 在线位图 */

/** 最近一次发送结果：0=成功 1=因邮箱满被丢弃（上层据此决定要不要下一拍补发） */
uint8_t Emm_LastSendFailed(void);

/** 读四台回包次数（诊断用，out 至少 4 字节，低 8 位） */
void    Emm_ReplyCounts(uint8_t *out);

/* ══════════════════════════════════════════════════════════════════
 * 塔吊：位置模式（0xFD）+ 回零（0x9A）
 * ══════════════════════════════════════════════════════════════════
 * 底盘用"速度模式"是因为要连续闭环；塔吊用"位置模式"是因为要"走到某高度
 * 停住"，位置环交给驱动器自己做（它内部 20kHz，比我们发速度命令稳得多）。
 */

/**
 * @brief 位置模式（手册 5.3.12，功能码 0xFD）
 * @param idx    电机索引（用 EMM_CRANE_LIFT / EMM_CRANE_EXT）
 * @param dir    >0 正转，<=0 反转
 * @param rpm    速度 0~3000（整数 RPM，不是 0.1RPM）
 * @param acc    加速度档位 0~255（公式同速度模式：acc 越大加速越快）
 * @param pulses 目标脉冲数。★3200 脉冲 = 电机 1 圈（1.8°电机、16 细分）
 * @param mode   0=相对上一目标  1=绝对坐标（相对零点）  2=相对当前位置
 * @param sync   1=先缓存等同步触发，0=立即执行
 * @return 0=已塞进 CAN 邮箱，1=发送失败（下一拍重试）
 */
uint8_t Emm_PosControl(uint8_t idx, int8_t dir, uint16_t rpm, uint8_t acc,
                       uint32_t pulses, uint8_t mode, uint8_t sync);

/**
 * @brief 触发回零（手册 5.4.2，功能码 0x9A）
 * @param mode 0=单圈就近  1=单圈方向  2=无限位碰撞回零（推荐塔吊用）
 *             3=限位开关，4=绝对坐标零点，5=上次掉电位置
 */
uint8_t Emm_Home(uint8_t idx, uint8_t mode);

/** 把"当前位置"设成绝对坐标零点（0 脉冲）。回零完成后可以再调一次对齐。 */
uint8_t Emm_ClearPos(uint8_t idx);

/** 单台立即停止（0xFE 98） */
uint8_t Emm_StopIdx(uint8_t idx);

/** 单台是否在线（400ms 内回过包） */
uint8_t Emm_OnlineIdx(uint8_t idx);

/** 6 台在线位图（bit0~3 底盘，bit4 上下，bit5 前后） */
uint8_t Emm_OnlineMaskAll(void);

/* ── 回零状态（3B）与回零参数（22/4C）── */

typedef struct {
    uint8_t  o_mode;    /* 回零模式 0..5（2=无限位碰撞回零） */
    uint8_t  o_dir;     /* 回零方向 0/1 */
    uint16_t o_vel;     /* 回零速度 RPM */
    uint32_t o_tm;      /* 回零超时 ms */
    uint16_t sl_vel;    /* 碰撞检测转速 */
    uint16_t sl_ma;     /* 碰撞检测电流 mA */
    uint16_t sl_ms;     /* 碰撞检测时间 ms */
    uint8_t  potF;      /* 上电自动回零 0/1 */
} emm_home_param_t;

/** 读回零状态（3B）：返回最近一次回包的状态字节，0xFF=还没读到。
 *  bit0 Enc_Rdy  bit1 Cal_Rdy  bit2 Org_SF(正在回零)  bit3 Org_CF(回零失败)
 *  bit4 Otp_TF   bit5 Ocp_TF */
uint8_t Emm_HomeStatus(uint8_t idx);

/** 主动发一次"读回零状态"（3B）。返回 0=已发 1=失败 */
uint8_t Emm_HomeStatusRead(uint8_t idx);

/** 读回零参数（22）。返回 0=已发 1=失败；结果用 Emm_HomeParamsGet 取 */
uint8_t Emm_HomeParamsRead(uint8_t idx);

/** 写回零参数（4C）。save=1 表示存到电机（掉电不丢）。
 *  返回 0=已发 1=失败；是否会接受要看电机回包（02/EE） */
uint8_t Emm_HomeParamsWrite(uint8_t idx, const emm_home_param_t *p, uint8_t save);

/** 取回零参数：1=有效并填好 out；0=还没读到 */
uint8_t Emm_HomeParamsGet(uint8_t idx, emm_home_param_t *out);

/** 强制中断并退出回零（9C） */
uint8_t Emm_HomeAbort(uint8_t idx);

/** 最近一次"写回零参数"电机的应答：0=没收到 0x02=成功 0xE2=参数错 0xEE=格式错 */
uint8_t Emm_HomeWriteStatus(uint8_t idx);

/** 调试：取最近收到的原始 CAN 帧（[n][id4 LE][len][data8]...），返回字节数 */
uint8_t Emm_RawSnapshot(uint8_t *out, uint8_t cap);

/** 实时转速 RPM（0x35 回包，带符号；0=没读到/静止） */
int16_t Emm_Rpm(uint8_t idx);

/** 相电流（0x27，mA） */
uint16_t Emm_CurRaw(uint8_t idx);

#endif
