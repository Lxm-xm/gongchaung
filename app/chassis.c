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
 *      如果某个轮子反向，核对 wheel_direction.h 中该轮的安装方向
 *   2) 再放到地上、低速（先把 VMAX_MMPS 改成 150）走 300mm
 *   3) 确认走的方向对（往 x 正方向）、没有画龙，再逐步提高速度
 */
#include "chassis.h"
#include "wheel_direction.h"
#include "emm_v5_wrap.h"
#include "odom.h"
#include "nav.h"
#include "frame.h"        /* EVT_xxx / FAULT_xxx */
#include "main.h"         /* HAL_GetTick */
#include <math.h>

/* ══════════════ 可调参数（都在这里，不用满文件找） ══════════════ */

/* 机械参数：和 odom.c 保持一致！ */
#define WHEEL_D_MM        80.0f      /* 轮子直径 */
#define HALF_DIAG_MM      202.7f     /* L+W（半对角），转弯半径用 */

/* 速度限制 */
#define VMAX_MMPS         ((float)CHASSIS_VMAX_MMPS)     /* 平移最大速度 mm/s */
#define WMAX_DPS          120.0f      /* 旋转最大角速度 °/s */
#define RPM_MAX           400        /* 单轮最大转速，防止写错参数飙车 */

/* 起步方式开关：
 *   0 = 逐台立即执行（默认，抗丢帧：丢一帧只是晚一次更新）
 *   1 = 同步触发（四轮起步完全对齐，但对丢帧零容忍，
 *       某台漏收一帧就彻底不转）
 *
 * ★等 CAN 做扎实了（自动重传打开、终端电阻 60Ω、不再丢帧），
 *   再改成 1 拿"起步对齐"的收益。 */
#define CHASSIS_SYNC_START  0

/* 调速命令发送策略：
 *   RPM_SEND_DUP：转速变化小于这个值（rpm）就不发，减少总线占用
 *   RPM_SEND_MAX：每 20ms 最多发几条调速命令（给位置查询留邮箱）
 * ★CAN 只有 3 个发送邮箱。一次把 4 条调速 + 1 条查询全塞进去，
 *   查询帧就容易被挤掉 → 电机被误判"掉线" → 车一顿一顿。 */
#define RPM_SEND_DUP        3
#define RPM_SEND_MAX        2U

/* 原地转身门限：
 *   位置进到 ARRIVE_MM 圈内、但朝向还差超过这个角度 → 只自转、不平移。
 *   这样角上的动作是"走到点 → 停住 → 原地转头 → 再走"，
 *   而不是"斜着一边走一边转"。
 *   5° 是个折中：太小会在最后几度反复挪，太大转向不平顺。 */
#define TURN_INPLACE_DEG    5.0f
/* 只在已对准航向的停稳点平移阶段检查，不限制起步前的原地转向。 */
#define LEG_YAW_LIMIT_DEG   15.0f
/* 转角前"完全停住"的时间（毫秒）。
 * 0 = 不停顿，进圈直接开始原地转（动作连贯但看起来是"边走边转"）；
 * 200 = 先彻底停死 200ms，再原地转（教科书式直角转弯，也更利于拍照/对位）。 */
#define TURN_SETTLE_MS      100U        /* 0.2 秒：看得见停顿又不拖沓 */

/* 控制增益（P 控制，先能走再谈调优） */
#define KP_POS            2.0f       /* mm/s per mm：位置误差 100mm → 200mm/s */
#define KP_YAW            2.5f       /* °/s   per °：角度误差 10°   → 40°/s  */

/* 航向环的 D 项（阻尼）：用"实测角速度"抑制过冲。
 * 原理：车还在往目标方向转（角速度同向）时，提前减一点输出，
 *       等它转到目标就不会冲过头再摆回来 —— 也就是消除"画龙/蛇行"。
 *   0    = 纯 P（现在的行为，会有 ±6mm 蛇行）
 *   0.5  = 推荐起点
 *   1.0+ = 阻尼很强，转得慢但很稳
 * ★实测角速度是从航向差分算出来的（模块只给角度，没有直接的角速度帧）。 */
#define KD_YAW            0.5f

/* 抛物线刹车用的减速度（mm/s²）。
 * 允许的最高速度按 v = √(2·a·(剩余距离)) 算，
 * 这样"从当前速度正好停在目标点"在物理上成立，不会冲过头。
 *   a 越大 → 刹车越狠、越晚开始减速
 *   a 越小 → 刹车越柔、越早开始减速
 * 从 VMAX=400 刹停需要的距离 = VMAX²/(2a)：
 *   a=400 → 200mm    a=600 → 133mm    a=800 → 100mm */
#define DECEL_MMPS2       400.0f

/* 到位判定 */
#define ARRIVE_MM          8.0f      /* 停稳航点的位置误差须小于 8 mm */
#define ARRIVE_YAW_DEG     2.3f      /* 角度误差 < 1.0°（越准，起步方向越正；
                                      * 但太小会在目标角附近反复微调、多花时间） */
#define PASS_MM           60.0f      /* 擦过半径：中间点不需要停稳，进这个圈就换下一个点 */
#define MOVE_ARRIVE_MM     8.0f      /* 视觉对位独立阈值：8mm */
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
static uint8_t          s_zero_cnt;                 /* 连续几拍"四轮目标都是 0"（急停迟滞用） */
static uint8_t          s_offline_cnt;              /* 连续几拍"电机不全在线"（掉线迟滞用） */
static uint8_t          s_send_cursor;              /* 调速命令轮转发送游标 */
static uint8_t          s_turn_phase;               /* 转角状态机：0=行驶 1=停稳 2=原地转 */
static uint32_t         s_turn_t0;                  /* 进入"停稳"的时刻 */
static float            s_leg_yaw;                  /* 本段行走时保持的朝向（段起点朝向） */
static uint8_t          s_leg_started;              /* 1 = 本段朝向已取样 */

/* 航向角速度的实测值（由航向差分得到，给 D 项用） */
static float            s_yaw_last;                 /* 上一拍的航向 */
static uint32_t         s_yaw_t_ms;                 /* 上一拍的时刻 */
static uint8_t          s_yaw_last_init;            /* 1 = 已有上一拍 */
static float            s_yaw_rate_dps;             /* 实测角速度 °/s */
static uint8_t          s_fault_sent;              /* 掉线故障只报一次 */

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

    /* ② ★按比例缩放（整体等比缩小），不要逐轮单独砍。
     *
     *   逐轮限幅（if (rpm > RPM_MAX) rpm = RPM_MAX）的毛病：
     *   转弯时四个轮子速度不一样，先撞上限的那个被砍、其它没砍，
     *   四个轮子之间的比例被破坏 → 车会走歪、转角不准。
     *
     *   正确做法：找出最快的那一个轮子，超限就把四轮一起按同一比例缩小，
     *   这样"运动方向和转向比例"保持不变，只是整体变慢。 */
    {
        const float v_limit = (float)RPM_MAX * 3.14159265f * WHEEL_D_MM / 60.0f;
        float vmax_wheel = 0.0f;
        uint8_t j;

        for (j = 0U; j < EMM_COUNT; j++) {
            float a = fabsf(v[j]);
            if (a > vmax_wheel) vmax_wheel = a;
        }
        if (vmax_wheel > v_limit) {
            float sc = v_limit / vmax_wheel;
            for (j = 0U; j < EMM_COUNT; j++) {
                v[j] *= sc;
            }
        }
    }

    /* ③ 线速度(mm/s) → 转速(rpm)，先把四台都算出来存进 target[] */
    {
        int16_t target[EMM_COUNT];
        uint8_t changed = 0U;

        for (i = 0U; i < EMM_COUNT; i++) {
            float   rpm_f = v[i] * 60.0f / (3.14159265f * WHEEL_D_MM);
            int16_t rpm;

            if (Wheel_Inverted(i)) rpm_f = -rpm_f;

            rpm = (int16_t)rpm_f;
            /* 上面已经按比例缩放过，这里只做最后的安全钳位 */
            if (rpm >  RPM_MAX) rpm =  RPM_MAX;
            if (rpm < -RPM_MAX) rpm = -RPM_MAX;
            if ((rpm > -RPM_DEADBAND) && (rpm < RPM_DEADBAND)) rpm = 0;

            target[i] = rpm;
            if ((rpm > (s_last_rpm[i] + 1)) || (rpm < (s_last_rpm[i] - 1))) {
                changed = 1U;
            }
        }

        /* ★四个轮子目标都是 0 → 用"立即停止"（FE 98 广播），不要发 0 转速。
         *   发 0 转速走的是减速斜坡：acc=200rpm/s，100rpm 要 0.5 秒才停，
         *   这段时间轮子还要再转约 0.83 圈 —— 就是"停下后又溜一圈"的原因。
         *
         * ★但必须加迟滞：接近目标时速度会在 0 附近来回跨阈值，
         *   如果每一拍都急停，就变成"急停→重新起步→急停"的死循环，
         *   表现是车尾段一顿一顿。所以要求连续 3 拍（60ms）都是 0 才急停。 */
        if ((target[0] == 0) && (target[1] == 0) &&
            (target[2] == 0) && (target[3] == 0)) {
            if (s_zero_cnt < 3U) s_zero_cnt++;
        } else {
            s_zero_cnt = 0U;
        }

        if (s_zero_cnt >= 3U) {
            if (s_stopped == 0U) {          /* 只在"还在动"时发一次急停 */
                if (Emm_AllStop() != 0U) return;
                s_stopped = 1U;
            }
            for (i = 0U; i < EMM_COUNT; i++) {
                s_last_rpm[i] = 0;
            }
            return;
        }

        /* ③ 下发
         * ★CHASSIS_SYNC_START = 1 时用"同步触发"：四台先缓存、再统一开跑，
         *   起步完全对齐——但它对丢帧【零容忍】：
         *   某台只要漏收一帧 F6，触发时它就完全没有命令、彻底不转。
         *   在 CAN 还没做扎实（没开自动重传、总线有丢帧）的阶段，
         *   这个模式会把"转速不对"放大成"完全不转"，所以先关掉。
         *   等 CAN 稳了（自动重传打开、60Ω 终端、不再丢帧），再打开。 */
#if (CHASSIS_SYNC_START != 0)
        if (changed != 0U) {
            for (i = 0U; i < EMM_COUNT; i++) {
                (void)Emm_SetSpeedSync(i, target[i]);
                s_last_rpm[i] = target[i];
            }
            Emm_TriggerSync();
        }
#else
        /* 逐台立即执行 + 限频轮转。
         * ★三层保护：
         *   ① 只有"真的塞进 CAN 邮箱"才记账；失败不记账，下一拍自动重试。
         *      （CAN 只有 3 个发送邮箱，一次连发 4 条时后两条会被丢，
         *        以前不管成败都记账 → 被丢的两台永远补不回来 → "后两台不转"）
         *   ② 变化小于 RPM_SEND_DUP 就不发（减少总线压力）
         *   ③ 每拍最多发 RPM_SEND_MAX 条，剩下的下一拍补（避免把邮箱塞爆，
         *      也给"位置查询帧"留出发送机会 —— 查询发不出去会导致误判断线） */
        {
            uint8_t sent  = 0U;
            uint8_t k;
            /* ★起步瞬间（上一拍还是"已停"）允许一次性发完四条。
             *   否则四个轮子的命令会被拆成两拍（相隔 20~40ms）下发，
             *   起步时前面的轮子先推、后面的还没动 → 车头被推得偏一下，
             *   看起来就是"转完 90° 起步往左偏"。 */
            uint8_t limit = (s_stopped != 0U) ? EMM_COUNT : RPM_SEND_MAX;

            for (k = 0U; (k < EMM_COUNT) && (sent < limit); k++) {
                int16_t diff;

                i = (uint8_t)((s_send_cursor + k) % EMM_COUNT);
                diff = (int16_t)(target[i] - s_last_rpm[i]);
                if ((diff >= RPM_SEND_DUP) || (diff <= -RPM_SEND_DUP)) {
                    if (Emm_SetSpeed(i, target[i]) == 0U) {
                        s_last_rpm[i] = target[i];
                        sent++;
                    }
                }
            }
            s_send_cursor = (uint8_t)((s_send_cursor + 1U) % EMM_COUNT);
        }
        (void)changed;
#endif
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
    float eth = norm180(tyaw - yaw);        /* 朝向还差多少度 */
    float d    = sqrtf(ex * ex + ey * ey);  /* 离目标还有多远 */

    float vxw = KP_POS * ex;                /* 世界系期望速度 */
    float vyw = KP_POS * ey;
    float vmag = sqrtf(vxw * vxw + vyw * vyw);

    float vxb, vyb, w;

    /* 纯跟踪：位置误差 → 平移速度，朝向误差 → 角速度，然后下发。
     * ★"到点停稳再原地转"不在这里，而在 Chassis_Update() 的航点分支里——
     *   本函数只负责"按给定朝向把车跟到某个点"。 */

    /* ── 限速：取"VMAX"和"抛物线刹车允许速度"里的较小者 ──
     *
     * 抛物线刹车：v_allow = √(2·a·剩余距离)
     *   这是"从当前速度匀减速、正好停在目标点"的物理公式。
     *   有了它，高速接近目标时不会冲过头，到点速度趋近 0。
     *
     * 和原来的纯 P 限幅的区别：
     *   纯 P：v = KP·d，速度随距离线性下降，到点时仍有 KP·d 的残余速度
     *   抛物线：v = √(2a·d)，越接近目标速度掉得越快，到点几乎静止
     */
    {
        float avail = d - ARRIVE_MM;        /* 还要走多远（扣掉"到点就算到了"的圈） */
        float v_brk;
        float v_cmd;

        if (avail < 0.0f) {
            avail = 0.0f;
        }
        v_brk = sqrtf(2.0f * DECEL_MMPS2 * avail);
        v_cmd = (v_brk < VMAX_MMPS) ? v_brk : VMAX_MMPS;

        if ((vmag > v_cmd) && (vmag > 0.001f)) {
            float sc = v_cmd / vmag;        /* ★按比例缩，方向不变 */
            vxw *= sc;
            vyw *= sc;
        }
    }

    /* 世界系 → 车体系（旋转 -yaw） */
    vxb =  vxw * c + vyw * s;    /*正方向车体速度*/
    vyb = -vxw * s + vyw * c;    /*左方向车体速度*/

    /* 朝向环 */
    /* P 项：拉回目标朝向；D 项：用实测角速度抑制过冲（消除蛇行） */
    w = KP_YAW * eth - KD_YAW * s_yaw_rate_dps;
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
    s_stopped = (Emm_AllStop() == 0U) ? 1U : 0U;
}

void Chassis_SetEventCallback(chassis_evt_cb_t cb)
{
    s_evt = cb;
}

void Chassis_Stop(void)
{
    uint8_t i;

    /* 即使轮速已归零，也要清除上一段的朝向和差分历史。 */
    s_mode = MODE_IDLE;
    s_turn_phase = 0U;
    s_leg_started = 0U;
    s_zero_cnt = 0U;
    s_yaw_last_init = 0U;
    s_yaw_rate_dps = 0.0f;
    if (s_stopped != 0U) return;

    /* 未入发送邮箱时不置已停标记，下一拍继续请求停车。 */
    if (Emm_AllStop() != 0U) return;

#if (CHASSIS_SYNC_START != 0)
    /* ★同步模式下要额外清"缓存区"：如果还有没被触发的旧命令，
     *   下次触发会把它们放出来，车会突然动一下。
     *   所以补一组"转速 0 + 触发"，确保缓存干净。 */
    for (i = 0U; i < EMM_COUNT; i++) {
        (void)Emm_SetSpeedSync(i, 0);
        s_last_rpm[i] = 0;
    }
    Emm_TriggerSync();
#else
    for (i = 0U; i < EMM_COUNT; i++) {
        s_last_rpm[i] = 0;
    }
#endif

    s_stopped = 1U;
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
    /* ── 0) 先更新"实测角速度"（给航向环 D 项用）──
     * 模块只输出角度、没有直接的角速度帧，所以用航向差分算：
     *     ω ≈ Δyaw / Δt
     * ★必须每拍只算一次（不管后面走哪个分支都用同一个值），
     *   否则多个分支各自算会用到不同的 dt，D 项会抖。 */
    {
        uint32_t now_yaw = HAL_GetTick();
        float    y_now   = Odom_YawDeg();

        if (s_yaw_last_init != 0U) {
            float dt_s = (float)(now_yaw - s_yaw_t_ms) / 1000.0f;
            if ((dt_s > 0.005f) && (dt_s < 0.2f)) {
                s_yaw_rate_dps = norm180(y_now - s_yaw_last) / dt_s;
            }
        } else {
            s_yaw_last_init = 1U;
            s_yaw_rate_dps  = 0.0f;
        }
        s_yaw_last   = y_now;
        s_yaw_t_ms   = now_yaw;
    }

    /* ── 安全 0：电机不全在线就绝不动 ──
     * 少一台在线，里程计会错、车会走歪，比停下更危险。
     *
     * ★但必须加迟滞：CAN 偶发丢包会让在线位图瞬间掉一位，
     *   如果一掉就急停，车会一顿一顿（实测日志里每次都是
     *   "[EVENT] 故障 arg1=2" 紧跟一次急停）。
     *   现在要求连续 5 拍（100ms）都不全在线才真停。 */
    if (Emm_OnlineMask() != 0x0FU) {
        s_offline_cnt++;
        if (s_offline_cnt < 5U) {
            return;                 /* 疑似偶发丢包：这拍不发新速度，保持原速 */
        }
        Chassis_Stop();
        if ((s_fault_sent == 0U) && (s_evt != 0)) {
            s_evt(EVT_FAULT, (uint8_t)(FAULT_MOTOR_OFF & 0xFFU), 0U);
            s_fault_sent = 1U;
        }
        return;
    }
    s_offline_cnt = 0U;
    s_fault_sent  = 0U;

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

        /* 停稳点的完整动作序列：
         *   ① 车头还没朝本段方向 → 【完全停死 200ms】 → ②【原地转到本段方向】
         *   ③ 朝这个方向【直行】到点 → ④ 到点后再检查一次朝向，不对就原地补转
         *
         * ★航点里的 yaw 是"到达该点时车头应朝的方向"，也就是"从上一个点走到
         *   这个点，车应当朝哪"。所以必须【先转好方向再走】，而不是走完再转。
         *   之前写成"走完再转"，车就会保持上一段朝向横着平移过去。 */
        if ((tp.flags & 0x01U) != 0U) {
            /* ── 阶段①：本段还没起步 → 先对准本段方向 ── */
            if (s_leg_started == 0U) {
                if (fabsf(eth) > ARRIVE_YAW_DEG) {
                    /* 先停稳 */
                    if (s_turn_phase == 0U) {
                        s_turn_phase = 1U;
                        s_turn_t0    = HAL_GetTick();
                    }
                    if (s_turn_phase == 1U) {
                        apply(0.0f, 0.0f, 0.0f);        /* 速度全 0 → 触发急停 */
                        if ((HAL_GetTick() - s_turn_t0) >= TURN_SETTLE_MS) {
                            s_turn_phase = 2U;
                        }
                        return;
                    }
                    /* 再原地转（平移速度 0，只出角速度） */
                    {
                        /* 原地转也带 D 项：不然 90° 会冲过头再摆回来 */
                        float w = KP_YAW * eth - KD_YAW * s_yaw_rate_dps;
                        if (w >  WMAX_DPS) w =  WMAX_DPS;
                        if (w < -WMAX_DPS) w = -WMAX_DPS;
                        apply(0.0f, 0.0f, w);
                    }
                    return;
                }
                /* 方向已经对上了 → 本段开走 */
                s_leg_yaw     = tp.yaw_deg;
                s_leg_started = 1U;
                s_turn_phase  = 0U;
            }

            /* ── 阶段②：朝本段方向直行到点 ── */
            if (d >= ARRIVE_MM) {
                if (fabsf(norm180(s_leg_yaw - Odom_YawDeg())) > LEG_YAW_LIMIT_DEG) {
                    Chassis_Stop();
                    if (s_evt != 0) s_evt(EVT_FAULT, FAULT_HEADING, tp.stage);
                    return;
                }
                track(tp.x_mm, tp.y_mm, s_leg_yaw);
                return;
            }

            /* ── 阶段③：位置到了，朝向还有点歪 → 原地补转 ── */
            if (fabsf(eth) > ARRIVE_YAW_DEG) {
                float w = KP_YAW * eth - KD_YAW * s_yaw_rate_dps;
                if (w >  WMAX_DPS) w =  WMAX_DPS;
                if (w < -WMAX_DPS) w = -WMAX_DPS;
                apply(0.0f, 0.0f, w);
                return;
            }
            /* 位置 + 朝向都到位 → 这个点完成 */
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

            s_turn_phase  = 0U;             /* 转角状态机复位 */
            s_leg_started = 0U;             /* 下一段重新取起始朝向（就是刚转到的朝向） */

            Nav_Advance();                  /* 吃掉这个点 */
            if (s_evt != 0) s_evt(EVT_ARRIVED, stg, 0U);

            /* 这一段走完了 → 报 STAGE_DONE，让上位机发下一段 */
            if (Nav_CountStage(stg) == 0U) {
                if (s_evt != 0) s_evt(EVT_STAGE_DONE, stg, 0U);
            }
        }
    }
}

/* ═══════════════════════════════════════════════════════════════════
 * 调试接口：读上次真正下发的转速
 * ═══════════════════════════════════════════════════════════════════
 * 为什么需要：车不动的时候分不清是"底盘没算速度"还是"算出来了电机没动"。
 * 把这个值发到上位机，一看就知道：
 *   一直是 0        → 底盘逻辑没往下发（队列空 / 状态不对 / 被安全条件拦住）
 *   有值但车不动    → 电机侧问题（没使能 / CAN 丢帧 / 方向）
 */
int16_t Chassis_LastRpm(uint8_t idx)
{
    if (idx >= EMM_COUNT) {
        return 0;
    }
    return s_last_rpm[idx];
}
