/**
 * @file    chassis.c
 * @brief   麦轮底盘运动控制实现
 *
 * ══════════════════════════════════════════════════════════════════════
 * 一、为什么麦轮的控制比差速车简单
 * ══════════════════════════════════════════════════════════════════════
 *   差速车必须"先转向、再前进"，朝向和运动方向绑死。
 *   麦轮可以"横着走、斜着走、原地转"——所以位置和朝向可以分开控制：
 *
 *      位置：算一个世界系速度 (vx, vy)  → 转到车体系 → 逆解给四个轮子
 *      朝向：单独用一个角度环，控制车头指向目标 yaw
 *
 *   这样车在"横移去对位"时车头还能保持不动，抓取时才能正对工位。
 *
 * ══════════════════════════════════════════════════════════════════════
 * 二、符号约定（和 odom.c / frame.h 必须完全一致）
 * ══════════════════════════════════════════════════════════════════════
 *   车体系：X = 车头方向，Y = 左侧，角度逆时针为正
 *   世界系：X = 初始车头方向，Y = 初始左侧，单位 mm
 *
 *   麦轮逆解（0=左前 1=右前 2=左后 3=右后）：
 *       FL = vx - vy - k·ω
 *       FR = vx + vy + k·ω
 *       RL = vx + vy - k·ω
 *       RR = vx - vy + k·ω        k = L+W（半对角），ω 单位 rad/s
 *
 *   校验：vx=1,vy=0,ω=0 → 四轮 +1（前进）✓
 *         vx=0,vy=1,ω=0 → FL=-1,FR=+1,RL=+1,RR=-1（左移）✓
 *         vx=0,vy=0,ω>0 → FL=-,FR=+,RL=-,RR=+（逆时针转）✓
 *
 * ══════════════════════════════════════════════════════════════════════
 * 三、三个安全保护（真车前必须有）
 * ══════════════════════════════════════════════════════════════════════
 *   1) 电机不全在线（enc_mask != 0x0F）→ 直接停车，不猜
 *   2) 速度限幅（VMAX_MMPS / WMAX_DPS / RPM_MAX）→ 防止参数写错就飙车
 *   3) 转速死区 → 小速度直接给 0，避免电机嗡嗡叫、也避免积分漂移
 *
 * ══════════════════════════════════════════════════════════════════════
 * 四、第一次上电测试的正确姿势
 * ══════════════════════════════════════════════════════════════════════
 *   1) 先把车**架起来**（轮子离地），确认方向：
 *      发一个目标点 (300, 0)，四个轮子应该同时向前转（车头方向）
 *      如果某个轮子反向 → 把 s_invert[] 里对应位置改成 1
 *   2) 再放到地上、低速（先把 VMAX_MMPS 改成 150）走 300mm
 *   3) 确认走的方向对（往 x 正方向）、没有画龙，再逐步提高速度
 */
#include "chassis.h"
#include "emm_v5_wrap.h"
#include "odom.h"
#include "nav.h"
#include "frame.h"        /* EVT_xxx / FAULT_xxx */
#include "main.h"         /* HAL_GetTick */
#include <math.h>

/* ══════════════ 可调参数（都在这里，不用满文件找） ══════════════ */

/* 机械参数：和 odom.c 保持一致！ */
#define WHEEL_D_MM        75.0f      /* 轮子直径 */
#define HALF_DIAG_MM      202.3f     /* L+W（半对角），转弯半径用 */

/* 速度限制 */
#define VMAX_MMPS         400.0f     /* 平移最大速度 mm/s */
#define WMAX_DPS          90.0f      /* 旋转最大角速度 °/s */
#define RPM_MAX           120        /* 单轮最大转速，防止写错参数飙车 */

/* 控制增益（P 控制，先能走再谈调优） */
#define KP_POS            2.0f       /* mm/s per mm：位置误差 100mm → 200mm/s */
#define KP_YAW            4.0f       /* °/s   per °：角度误差 10°   → 40°/s  */

/* 到位判定 */
#define ARRIVE_MM         25.0f      /* 位置误差 < 25mm */
#define ARRIVE_YAW_DEG     3.0f      /* 角度误差 < 3° */
#define PASS_MM           60.0f      /* 擦过半径：中间点不需要停稳，进这个圈就换下一个点 */
#define MOVE_ARRIVE_MM     8.0f      /* 视觉对位要求更准：8mm */
#define MOVE_TIMEOUT_MS  3000U       /* 对位超过 3 秒判定失败 */

/* 转速死区：绝对值小于这个数就按 0 处理 */
#define RPM_DEADBAND       2

/* ══════════════ 内部状态 ══════════════ */

typedef enum {
    MODE_IDLE = 0,   /* 没有目标，停着 */
    MODE_NAV,        /* 跟随 nav 队列 */
    MODE_MOVE        /* 视觉对位：走到一个临时目标点 */
} chassis_mode_t;

static chassis_mode_t   s_mode;
static chassis_evt_cb_t s_evt;                     /* 事件回调（可为 0） */
static int16_t          s_last_rpm[EMM_COUNT];     /* 上次下发的转速，用来去重 */
static uint8_t          s_stopped;                 /* 1 = 已经发过停车指令 */
static uint8_t          s_fault_sent;              /* 掉线故障只报一次 */

/* ★方向修正表：某台电机装反了，就把对应位置 1。
 *   这样只改这张表，不用动下面的运动学公式（公式一改，横移和转向全乱）。
 *
 *   实测：2、4 号（下标 1、3）是镜像安装，需要取反才能和 1/3 同向。
 *   如果换车/换电机，重新做一次"架起来看四轮转向"的测试再改这里。 */
static const uint8_t s_invert[EMM_COUNT] = { 0U, 1U, 0U, 1U };
/*                                            LF  RF  LB  RB  */

/* 视觉对位的临时目标（世界系） */
static float    s_move_x;
static float    s_move_y;
static float    s_move_yaw;
static uint32_t s_move_t0;

#define DEG2RAD  0.017453292519943295f   /*把「度」乘上它 → 变「弧度*/
#define RAD2DEG  57.29577951308232f      /*把「弧度」乘上它 → 变「度」*/

/* 把角度规整到 [-180, 180]，否则"359° 和 -1° 差 2°"会被算成 360° */
static float norm180(float a)
{
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/**
 * @brief 麦轮逆解：车体系速度 → 四个轮子的 rpm，并下发（rpm 为目标速度）
 * @param vx     车体前向速度 mm/s
 * @param vy     车体左向速度 mm/s
 * @param w_dps  角速度 °/s（逆时针正）
 * @note  只有转速"变化超过 1rpm"才真的发 CAN：四台 20ms 全发是能承受的，
 *        但去重以后总线更干净，调试时也更清楚。
 */
static void apply(float vx, float vy, float w_dps)
{
    const float w = w_dps * DEG2RAD;        /* rad/s */
    const float k = HALF_DIAG_MM;           /* mm */
    float v[EMM_COUNT];
    uint8_t i;

    /* ① 逆解（顺序：0=LF 1=RF 2=LB 3=RB） */
    v[0] = vx - vy - k * w;
    v[1] = vx + vy + k * w;
    v[2] = vx + vy - k * w;
    v[3] = vx - vy + k * w;

    /* ② 线速度(mm/s) → 转速(rpm)：v / 周长 × 75.0 */
    for (i = 0U; i < EMM_COUNT; i++) {
        float   rpm_f = v[i] * 60.0f / (3.14159265f * WHEEL_D_MM);
        int16_t rpm;

        if (s_invert[i] != 0U) rpm_f = -rpm_f;

        rpm = (int16_t)rpm_f;
        if (rpm >  RPM_MAX) rpm =  RPM_MAX;
        if (rpm < -RPM_MAX) rpm = -RPM_MAX;
        if ((rpm > -RPM_DEADBAND) && (rpm < RPM_DEADBAND)) rpm = 0;

        if ((rpm > (s_last_rpm[i] + 1)) || (rpm < (s_last_rpm[i] - 1))) {
            (void)Emm_SetSpeed(i, rpm);
            s_last_rpm[i] = rpm;
        }
    }

    s_stopped = 0U;                         /* 现在在动，解除"已停车"锁存 */
}

/**
 * @brief 通用跟踪：给一个世界系目标点 + 目标朝向，算速度并下发
 */
static void track(float tx, float ty, float tyaw)
{
    const float yaw = Odom_YawDeg();
    const float c   = cosf(yaw * DEG2RAD);
    const float s   = sinf(yaw * DEG2RAD);

    float ex = tx - Odom_X();               /* 世界系位置误差 */
    float ey = ty - Odom_Y();

    float vxw = KP_POS * ex;                /* 世界系期望速度 */
    float vyw = KP_POS * ey;
    float vmag = sqrtf(vxw * vxw + vyw * vyw);

    float vxb, vyb, w;

    /* 限速：误差很大时不至于一步冲出去 */
    if (vmag > VMAX_MMPS) {
        float sc = VMAX_MMPS / vmag;
        vxw *= sc;
        vyw *= sc;
    }

    /* 世界系 → 车体系（旋转 -yaw） */
    vxb =  vxw * c + vyw * s;    /*正方向车体速度*/
    vyb = -vxw * s + vyw * c;    /*左方向车体速度*/

    /* 朝向环 */
    w = KP_YAW * norm180(tyaw - yaw);   /*车体角速度*/
    if (w >  WMAX_DPS) w =  WMAX_DPS;
    if (w < -WMAX_DPS) w = -WMAX_DPS;

    apply(vxb, vyb, w);
}

/* ══════════════ 对外接口 ══════════════ */

void Chassis_Init(void)
{
    uint8_t i;

    s_mode     = MODE_IDLE;
    s_evt      = 0;
    s_stopped  = 1U;                        /* 上电就是"已停"状态 */
    s_fault_sent = 0U;

    for (i = 0U; i < EMM_COUNT; i++) {
        s_last_rpm[i] = 0;
        (void)Emm_Enable(i, true);          /* ★四台全部使能，缺一台车都走不直 */
    }

    /* ★主动停一次：电机独立供电，可能还带着上次的转速命令。
     * 只复位 MCU 不会复位电机，不主动停的话电机会继续按旧转速转。 */
    (void)Emm_AllStop();
}

void Chassis_SetEventCallback(chassis_evt_cb_t cb)
{
    s_evt = cb;
}

void Chassis_Stop(void)
{
    uint8_t i;

    if (s_stopped != 0U) return;            /* 已经停了，不要每 20ms 刷一次 CAN */

    (void)Emm_AllStop();                    /* 广播：四台同一个帧里同时停 */
    for (i = 0U; i < EMM_COUNT; i++) {
        s_last_rpm[i] = 0;
    }
    s_stopped = 1U;
    s_mode    = MODE_IDLE;
}


bool Chassis_IsStill(void)
{
    uint8_t i;

    for (i = 0U; i < EMM_COUNT; i++) {
        if (s_last_rpm[i] != 0) return false;
    }
    return true;
}

/*车体坐标系相对移动,视觉对位*/
void Chassis_MoveBy(int16_t dx_mm, int16_t dy_mm)
{
    const float yaw = Odom_YawDeg();
    const float c   = cosf(yaw * DEG2RAD);
    const float s   = sinf(yaw * DEG2RAD);

    /* 车体系偏移 → 世界系目标点 */
    s_move_x   = Odom_X() + (float)dx_mm * c - (float)dy_mm * s;
    s_move_y   = Odom_Y() + (float)dx_mm * s + (float)dy_mm * c;
    s_move_yaw = yaw;                       /* 对位时保持车头不动 */
    s_move_t0  = HAL_GetTick();
    s_mode     = MODE_MOVE;
}

void Chassis_Update(void)
{
    /* ── 安全 0：电机不全在线就绝不动 ──
     * 少一台在线，里程计会错、车会走歪，比停下更危险。 */
    if (Emm_OnlineMask() != 0x0FU) {
        Chassis_Stop();
        if ((s_fault_sent == 0U) && (s_evt != 0)) {
            s_evt(EVT_FAULT, (uint8_t)(FAULT_MOTOR_OFF & 0xFFU), 0U);
            s_fault_sent = 1U;
        }
        return;
    }
    s_fault_sent = 0U;

    /* ── 模式 1：视觉对位（走到临时目标点就结束） ── */
    if (s_mode == MODE_MOVE) {
        float dx = s_move_x - Odom_X();
        float dy = s_move_y - Odom_Y();
        float d  = sqrtf(dx * dx + dy * dy);

        if (d < MOVE_ARRIVE_MM) {           /* 到位 */
            Chassis_Stop();
            s_mode = MODE_NAV;
            if (s_evt != 0) s_evt(EVT_VISION_DONE, 0U, 0U);
            return;
        }
        if ((HAL_GetTick() - s_move_t0) > MOVE_TIMEOUT_MS) {   /* 走不到 */
            Chassis_Stop();
            s_mode = MODE_NAV;
            if (s_evt != 0) s_evt(EVT_FAULT, (uint8_t)(FAULT_VISION_FAIL & 0xFFU), 0U);
            return;
        }
        track(s_move_x, s_move_y, s_move_yaw);
        return;
    }

    /* ── 模式 2：跟随航点队列 ── */
    {
        NavPoint_t tp;
        float d, eth;

        if (!Nav_Current(&tp)) {            /* 队列空：停 */
            Chassis_Stop();
            return;
        }

        d   = sqrtf((tp.x_mm - Odom_X()) * (tp.x_mm - Odom_X()) +
                    (tp.y_mm - Odom_Y()) * (tp.y_mm - Odom_Y()));
        eth = norm180(tp.yaw_deg - Odom_YawDeg());

        /* 两种"到达"：
         *   flags bit0 = 1 → 停稳点：位置 25mm 内 且 朝向 3° 内 才算到
         *   flags bit0 = 0 → 擦过点：进 60mm 圈就换下一个，不停车（走折线更顺） */
        if ((tp.flags & 0x01U) != 0U) {
            if (!((d < ARRIVE_MM) && (fabsf(eth) < ARRIVE_YAW_DEG))) {
                s_mode = MODE_NAV;
                track(tp.x_mm, tp.y_mm, tp.yaw_deg);
                return;
            }
        } else {
            if (d >= PASS_MM) {
                s_mode = MODE_NAV;
                track(tp.x_mm, tp.y_mm, tp.yaw_deg);
                return;
            }
        }

        /* 走到这里就是"这个点完成了" */
        {
            uint8_t stg = tp.stage;

            Nav_Advance();                  /* 吃掉这个点 */
            if (s_evt != 0) s_evt(EVT_ARRIVED, stg, 0U);

            /* 这一段走完了 → 报 STAGE_DONE，让上位机发下一段 */
            if (Nav_CountStage(stg) == 0U) {
                if (s_evt != 0) s_evt(EVT_STAGE_DONE, stg, 0U);
            }
        }
    }
}
