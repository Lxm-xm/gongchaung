/* X42S 单轴回零监控。在任务中调用，不在 CAN 中断中等待或发包。 */
#include "crane_home.h"
#include "emm_v5_wrap.h"
#include "emm_v5.h"
#include "bsp_can.h"
#include <string.h>

/* 调试保护值，单位 ms。位置按 Emm 的 65536 计数/圈。
 * 不能代替硬限位。失去反馈时请求退出，不解除升降轴保持力。 */
#define STALE_MS 300U
#define NO_PROGRESS_MS 320U
#define LIFT_RELEASE_WAIT_MS 600U
#define EXT_RELEASE_WAIT_MS 1600U
#define RETREAT_SYNC_MS 120U /* 位置和速度各 80 ms 更新，允许一轮加任务调度余量 */
#define NEAR_ZERO_COUNTS 512L /* 本车退让 2°，约 364 计数 */
#define QUERY_MS 200U
#define MAX_HOME_MS 8000U
#define MAX_CONTACT_RPM 90U
/* 5/6 号高速碰撞回零沿用实车试验的额外保护。相电流来自周期回包，
 * 软件中断无法消除首次撞击，不能替代机械防坠、限位和缓冲。 */
#define NORMAL_CONTACT_RPM 60U
#define FAST_CURRENT_MA 4000U
#define FAST_STALL_MS 120U
/* 快速回零：低速且电流≥阈值，要持续这么久还没等到驱动完成才判保护。
 * 实测驱动从撞停到回 9A 9F 需要 >120ms，原来的 120ms 会在完成前把动作掐掉。 */
#define FAST_CONTACT_WAIT_MS 400U
#define FAST_FEEDBACK_MS 190U
#define FAST_LINK_MS 240U
#define FAST_TRAVEL_MS 2450U
#define READ_VALID_MS 60000U

enum { CONTACT_NONE, CONTACT_CONFIRMED, RETREAT_BEFORE_SPEED };
typedef struct {
    uint8_t data[35], used, total;
} Packet;
typedef struct {
    Packet rx;
    emm_home_param_t param, requested;
    uint32_t query_at, read_at, status_at, pos_at, rpm_at, current_at;
    uint32_t started, moved, speed_at, abort_at;
    int32_t last_pos;
    uint16_t limit, retreat, peak, stopped_ma, elapsed;
    uint8_t status, param_state, phase, attempts, wr, valid, verify;
    uint8_t state, ack, motor, firmware, mode, abort_pending, stop_ack;
    bool pos_seen, speed_seen, current_seen, slow, complete, reserved;
    bool travelled;
    uint8_t contact_or_retreat;
} Axis;
static Axis axes[2];

static Axis *axis(uint8_t i)
{
    if (i < EMM_CRANE_LIFT || i > EMM_CRANE_EXT) return NULL;
    return &axes[i - EMM_CRANE_LIFT];
}

static bool active(const Axis *a)
{
    return a->state == HOME_WAIT || a->state == HOME_BUSY;
}

bool Crane_Active(void)
{
    for (unsigned k=0; k<2; ++k)
        if (active(&axes[k]) || axes[k].abort_pending ||
            (axes[k].status != 0xff && (axes[k].status & 4))) return true;
    return false;
}

void Crane_Init(void)
{
    memset(axes, 0, sizeof axes);
    for (unsigned k=0; k<2; ++k) {
        axes[k].status = axes[k].motor = 0xff;
        axes[k].retreat = 0xffff;
    }
}

static uint16_t be16(const uint8_t *b)
{
    return (uint16_t)((b[0]<<8) | b[1]);
}

static bool sane(const emm_home_param_t *p)
{
    return p && p->o_mode<=5 && p->o_dir<=1 && p->o_vel<=3000 &&
           p->sl_vel<=3000 && p->sl_ma<=5000 && p->potF<=1;
}

static bool contact_params_ok(const emm_home_param_t *p, uint16_t limit)
{
    /* 用户要求：不再按调试保护范围拦截回零参数（速度/超时/检测值等）。 */
    (void)p;
    (void)limit;
    return true;
}

static bool fast_contact(const Axis *a)
{
    return a->mode==2 && a->param.o_vel>NORMAL_CONTACT_RPM;
}

static bool same(const emm_home_param_t *a, const emm_home_param_t *b)
{
    return a->o_mode==b->o_mode && a->o_dir==b->o_dir && a->o_vel==b->o_vel &&
           a->o_tm==b->o_tm && a->sl_vel==b->sl_vel && a->sl_ma==b->sl_ma &&
           a->sl_ms==b->sl_ms && a->potF==b->potF;
}

/* 只接收当前查询的连续分包，最终字节必须为自由协议校验码 6B。
 * 22: 15 参数 + 6B。42: Emm 31 字节，X 35 字节（不含地址和功能码）。 */
static int assemble(Packet *r, uint8_t packet, const uint8_t *d, uint8_t len)
{
    if (packet==0) {
        if (len!=8) return -1;
        if (d[0]==0x22) r->total=16;
        else if (d[1]==0x21 && d[2]==0x15) r->total=31;
        else if (d[1]==0x25 && d[2]==0x18) r->total=35;
        else return -1;
        r->used=0;
    }
    if (!r->total || packet*7U!=r->used || r->used>=r->total) return -1;
    unsigned n=r->total-r->used;
    if (n>7) n=7;
    if (len!=n+1) return -1;
    memcpy(r->data+r->used,d+1,n);
    r->used+=n;
    if (r->used!=r->total) return 0;
    return r->data[r->used-1]==0x6b ? 1 : -1;
}

enum { NONE, WRITE_DELAY, READ_HOME, CONFIG_DELAY, READ_CONFIG, RETREAT_DELAY, MOTOR_DELAY };

static void phase(Axis *a, uint8_t p)
{
    a->phase=p;
    a->query_at=HAL_GetTick();
    a->rx.used=a->rx.total=0;
}

/* 0xFD 两包共用一轮。驱动确认包和同轴查询的首包 ID 相同，
 * 避免在对方准备应答时再排入同轴请求。停止与中断不走这个入口。 */
bool Crane_ReservePosition(uint8_t idx)
{
    Axis *a=axis(idx);
    if (!a || a->phase || a->reserved || Crane_Active()) return false;
    a->reserved=true;
    return true;
}

/* 每台驱动每拍只给一条查询。启动、写入和停止也使用该轴的轮询时隙。 */
bool Crane_UsePollSlot(uint8_t idx)
{
    Axis *a=axis(idx);
    if (!a || !a->reserved) return false;
    a->reserved=false;
    return true;
}

static void query(Axis *a, uint8_t idx, uint8_t p)
{
    phase(a,p);
    ++a->attempts;
    a->reserved=true;
    if (p==READ_HOME) Emm_V5_Origin_Read_Params(Emm_Node(idx));
    else Emm_V5_Read_Motor_Conf_Params(Emm_Node(idx));
}

static void clear_read(Axis *a)
{
    a->valid=0;
    a->limit=0;
    a->firmware=0;
    a->retreat=0xffff;
    a->motor=0xff;
    a->attempts=0;
}

uint8_t Emm_HomeParamsRead(uint8_t idx)
{
    Axis *a=axis(idx);
    if (!a || a->phase || a->reserved || Crane_Active()) return 1;
    clear_read(a);
    a->param_state=PARAM_PENDING;
    query(a,idx,READ_HOME);
    return 0; /* 异步执行，超时只重试读取 */
}

uint8_t Emm_HomeParamsWrite(uint8_t idx, const emm_home_param_t *p, uint8_t save)
{
    Axis *a=axis(idx);
    if (!a || a->phase || a->reserved || Crane_Active() || !sane(p) || save>1 ||
        !Emm_OnlineIdx(idx)) return 1;
    if (p->o_mode==2 && (!a->valid || !a->limit || a->firmware!=1 ||
        !contact_params_ok(p,a->limit))) return 1;
    clear_read(a);
    a->requested=*p;
    a->wr=0;
    a->verify=1;
    a->param_state=PARAM_VERIFY;
    phase(a,WRITE_DELAY);
    a->reserved=true;
    Emm_V5_Origin_Modify_Params(Emm_Node(idx),save,p->o_mode,p->o_dir,p->o_vel,
                               p->o_tm,p->sl_vel,p->sl_ma,p->sl_ms,p->potF);
    if (Emm_LastSendFailed()) {
        a->param_state=PARAM_SEND_ERR;
        phase(a,NONE);
        return 1;
    }
    return 0;
}

static void params_rx(Axis *a, uint8_t pkt, const uint8_t *d, uint8_t len)
{
    if ((d[0]==0x22 && a->phase!=READ_HOME) ||
        (d[0]==0x42 && a->phase!=READ_CONFIG)) return;
    int rc=assemble(&a->rx,pkt,d,len);
    if (rc<0) {
        a->rx.total=0;
        if (d[0]==0x22) a->param_state=PARAM_BAD;
        return;
    }
    if (!rc) return;
    const uint8_t *b=a->rx.data;
    if (d[0]==0x42) {
        a->firmware=(a->rx.total==31) ? 1 : 2;
        a->limit=be16(b+(a->firmware==1 ? 12 : 14));
        if (a->limit>5000) a->limit=0;
        a->attempts=0;
        phase(a,RETREAT_DELAY);
        return;
    }
    emm_home_param_t p={b[0],b[1],be16(b+2),((uint32_t)be16(b+4)<<16)|be16(b+6),
                        be16(b+8),be16(b+10),be16(b+12),b[14]};
    if (!sane(&p)) { a->param_state=PARAM_BAD; return; }
    a->param=p;
    a->valid=1;
    a->read_at=HAL_GetTick();
    if (a->verify) {
        if (a->wr==0xe2 || a->wr==0xee) a->param_state=PARAM_REJECTED;
        else a->param_state=same(&a->requested,&p) ? PARAM_MATCH : PARAM_MISMATCH;
        a->verify=0;
    } else a->param_state=PARAM_OK;
    a->attempts=0;
    phase(a,CONFIG_DELAY);
}

static void service_query(Axis *a, uint8_t idx, uint32_t now)
{
    uint32_t dt=now-a->query_at;
    switch (a->phase) {
    case WRITE_DELAY:
        if (dt>=100) query(a,idx,READ_HOME);
        break;
    case READ_HOME: case READ_CONFIG:
        if (dt<QUERY_MS) break;
        if (a->attempts<3) query(a,idx,a->phase);
        else if (a->phase==READ_HOME) {
            if (a->param_state!=PARAM_BAD) a->param_state=PARAM_TIMEOUT;
            phase(a,NONE);
        } else { a->attempts=0; phase(a,RETREAT_DELAY); }
        break;
    case CONFIG_DELAY:
        if (dt>=40) query(a,idx,READ_CONFIG);
        break;
    case RETREAT_DELAY:
        if (a->retreat!=0xffff || (a->attempts>=3 && dt>=100)) {
            a->attempts=0;
            phase(a,MOTOR_DELAY);
        } else if (dt>=(a->attempts ? 100U : 40U)) {
            ++a->attempts;
            a->reserved=true;
            a->query_at=now;
            X_V2_Origin_Read_SL_RP(Emm_Node(idx));
        }
        break;
    case MOTOR_DELAY:
        if (a->motor!=0xff || (a->attempts>=3 && dt>=100)) phase(a,NONE);
        else if (dt>=(a->attempts ? 100U : 20U)) {
            ++a->attempts;
            a->reserved=true;
            a->query_at=now;
            Emm_V5_Read_Sys_Params(Emm_Node(idx),S_FLAG);
        }
        break;
    default: break;
    }
}

uint8_t Emm_HomeParamsGet(uint8_t idx, emm_home_param_t *out)
{
    Axis *a=axis(idx);
    if (!a || !out || !a->valid) return 0;
    *out=a->param;
    return 1;
}

uint8_t Emm_HomeWriteStatus(uint8_t idx)
{
    Axis *a=axis(idx);
    return a ? a->wr : 0;
}

uint8_t Emm_HomeStatus(uint8_t idx)
{
    Axis *a=axis(idx);
    return a && HAL_GetTick()-a->status_at<=STALE_MS ? a->status : 0xff;
}

uint8_t Emm_HomeStatusRead(uint8_t idx)
{
    if (!axis(idx) || axis(idx)->reserved || axis(idx)->phase) return 1;
    axis(idx)->reserved=true;
    Emm_V5_Read_Sys_Params(Emm_Node(idx),S_OFLAG);
    return Emm_LastSendFailed();
}

/* 不把 0x03 当作本次回零成功。至少要见到 9A 9F 或真实的忙→就绪，
 * 后者没有完成应答，单列为“已结束，待核对”。 */
static void request_stop(Axis *a, uint8_t idx, uint8_t reason)
{
    if (!a->abort_pending) {
        a->state=reason;
        a->abort_pending=1;
        a->stop_ack=0;
    }
    a->reserved=true;
    a->abort_at=HAL_GetTick();
    Emm_V5_Origin_Interrupt(Emm_Node(idx));
}

uint8_t Emm_HomeAbort(uint8_t idx)
{
    Axis *a=axis(idx);
    if (!a) return 1;
    request_stop(a,idx,HOME_ABORTED);
    return Emm_LastSendFailed();
}

void Crane_AbortAll(void)
{
    for (uint8_t i=EMM_CRANE_LIFT; i<=EMM_CRANE_EXT; ++i) {
        Axis *a=axis(i);
        if (active(a) || a->abort_pending || (a->status!=0xff && (a->status&4)))
            (void)Emm_HomeAbort(i);
    }
}

uint8_t Emm_Home(uint8_t idx, uint8_t mode)
{
    Axis *a=axis(idx);
    uint32_t now=HAL_GetTick();
    if (!a || mode>5) return 2;
    if (a->reserved || Crane_Active() || !Emm_OnlineIdx(idx) || !a->pos_seen ||
        now-a->pos_at>STALE_MS || !a->speed_seen || now-a->rpm_at>STALE_MS ||
        Emm_Rpm(idx)!=0 || (Emm_HomeStatus(idx)&0x37)!=3) return 5;
    if (!a->valid || a->phase || now-a->read_at>READ_VALID_MS ||
        (a->param_state!=PARAM_OK && a->param_state!=PARAM_MATCH)) return 6;
    if (mode==2) {
        if (a->firmware!=1 || !a->limit || a->motor==0xff || !(a->motor&1) ||
            (a->motor&8) || !a->current_seen || now-a->current_at>STALE_MS) return 8;
    }
    a->mode=mode;
    a->state=HOME_WAIT;
    a->ack=a->stop_ack=0;
    a->peak=a->elapsed=a->stopped_ma=0;
    a->slow=a->complete=false;
    a->travelled=false;
    a->contact_or_retreat=CONTACT_NONE;
    a->reserved=true;
    a->started=a->moved=now;
    a->last_pos=Emm_PosTotal(idx);
    Emm_V5_Origin_Trigger_Return(Emm_Node(idx),mode,false);
    if (Emm_LastSendFailed()) {
        a->state=HOME_REJECTED;
        return 1;
    }
    return 0;
}

void Crane_Position(uint8_t idx, int32_t pos)
{
    Axis *a=axis(idx);
    if (!a) return;
    a->pos_at=HAL_GetTick();
    a->pos_seen=true;
    int64_t diff=(int64_t)pos-a->last_pos;
    if (diff>64 || diff< -64) {
        if (active(a) && a->mode==2) {
            bool toward=a->param.o_dir ? diff<0 : diff>0;
            if (toward && !a->slow) a->travelled=true;
            /* 位置与转速异步。6 号以 30 rpm 回零时，位置已经从 43 退至
             * 118，速度仍是 -3 rpm。暂存这次反向位移，等待下一帧低速确认。
             * 新的显著位移覆盖候选记录，moved 同步记录该位移的时间。 */
            if (a->contact_or_retreat==RETREAT_BEFORE_SPEED)
                a->contact_or_retreat=CONTACT_NONE;
            if (!toward && a->travelled && a->state==HOME_BUSY) {
                if (a->slow) a->contact_or_retreat=CONTACT_CONFIRMED;
                else if (idx==EMM_CRANE_EXT && pos>=-NEAR_ZERO_COUNTS && pos<=NEAR_ZERO_COUNTS)
                    a->contact_or_retreat=RETREAT_BEFORE_SPEED;
            }
        }
        a->last_pos=pos;
        a->moved=a->pos_at;
    }
}

void Crane_Rx(uint8_t idx, uint8_t pkt, const uint8_t *d, uint8_t n)
{
    Axis *a=axis(idx);
    if (!a || !d || n<2 || n>8) return;
    if (d[0]==0x22 || d[0]==0x42) {
        params_rx(a,pkt,d,n);
        return;
    }
    if (pkt || d[n-1]!=0x6b) return;
    uint32_t now=HAL_GetTick();
    if (n==4 && d[0]==0x3f) { a->retreat=be16(d+1); return; }
    if (n==4 && d[0]==0x27) {
        uint16_t ma=be16(d+1);
        a->current_at=now;
        a->current_seen=true;
        if (active(a)) {
            if (ma>a->peak) a->peak=ma;
            if (a->slow && ma>a->stopped_ma) a->stopped_ma=ma;
            /* 先锁存保护结果，避免同轮稍后的 3B 就绪回包覆盖它。 */
            if (fast_contact(a) && ma>=FAST_CURRENT_MA) {
                a->elapsed=(uint16_t)(now-a->started);
                request_stop(a,idx,HOME_PROTECT);
                return;
            }
            if (a->slow && a->travelled && a->state==HOME_BUSY && ma>=a->param.sl_ma)
                a->contact_or_retreat=CONTACT_CONFIRMED;
        }
        return;
    }
    if (n==5 && d[0]==0x35 && d[1]<=1) {
        a->rpm_at=now;
        a->speed_seen=true;
        if (active(a)) {
            /* 撞停时 0x35 转速读数在 ±15 rpm 抖动，用 <=1 永远进不了"慢速"分支；
             * 高速回零（vel>60）放宽到 20 rpm（仍远低于 90 rpm 搜索速度）。
             * 普通回零维持 <=1，不改变既有判定。 */
            if (be16(d+2)<=((fast_contact(a)) ? 20U : 1U)) {
                if (!a->slow) {
                    a->speed_at=now;
                    a->contact_or_retreat=(a->contact_or_retreat==RETREAT_BEFORE_SPEED &&
                        now-a->moved<=RETREAT_SYNC_MS) ? CONTACT_CONFIRMED : CONTACT_NONE;
                }
                a->slow=true;
            } else a->slow=false;
        }
        return;
    }
    if (n!=3) return;
    uint8_t x=d[1];
    switch (d[0]) {
    case 0x4c:
        if (a->verify && (x==2 || x==0xe2 || x==0xee)) a->wr=x;
        break;
    case 0x3a:
        a->motor=x;
        if (active(a) && ((x&8) || !(x&1))) request_stop(a,idx,HOME_PROTECT);
        break;
    case 0x9c:
        if (a->abort_pending) a->stop_ack=x;
        break;
    case 0x9a:
        if (a->state==HOME_UNCONFIRMED && x==0x9f && now-a->status_at<STALE_MS &&
            now-a->started<=(uint32_t)a->elapsed+400U) {
            a->state=HOME_DONE;
            a->ack=x;
            break;
        }
        if (!active(a)) break;
        a->ack=x;
        if (x==0x9f) a->complete=true;
        if (x==0xe2 || x==0xee) request_stop(a,idx,HOME_REJECTED);
        break;
    case 0x3b:
        a->status=x;
        a->status_at=now;
        if (a->abort_pending) {
            if (!(x&4) && (a->stop_ack==2 || now-a->abort_at>=40)) a->abort_pending=0;
            break;
        }
        if (!active(a)) break;
        if ((x&0x33)!=3) request_stop(a,idx,HOME_PROTECT);
        else if (x&8) {
            if (x&4) request_stop(a,idx,HOME_FAILED);
            else a->state=HOME_FAILED;
        } else if (x&4) a->state=HOME_BUSY;
        else if (a->complete) a->state=HOME_DONE;
        else if (a->state==HOME_BUSY) a->state=HOME_UNCONFIRMED;
        break;
    default: break;
    }
}

/* 实测 6 号退让后电流已从 711 降到 169 mA，3B 仍报忙。
 * 只在接近零点、已接触或反向退让且负载已卸下时，允许再等几帧。
 * 本车 2° 退让时 6 号在 560 ms 后仅回退到 134 计数，电流降至 16 mA。
 * 从低速开始，5 号最多 600 ms，6 号最多 1600 ms；高电流仍按 320 ms 保护。
 * 最终状态只由驱动回包决定，位置为 0 本身不等于回零成功。 */
static bool wait_for_release(const Axis *a, uint8_t idx, uint32_t now)
{
    int32_t pos=Emm_PosTotal(idx);
    uint32_t limit=idx==EMM_CRANE_EXT ? EXT_RELEASE_WAIT_MS : LIFT_RELEASE_WAIT_MS;
    return a->state==HOME_BUSY && a->travelled &&
           a->contact_or_retreat==CONTACT_CONFIRMED && a->slow &&
           now-a->speed_at<limit && now-a->current_at<=120U &&
           now-a->pos_at<=120U && now-a->rpm_at<=120U && now-a->status_at<=120U &&
           pos>=-NEAR_ZERO_COUNTS && pos<=NEAR_ZERO_COUNTS &&
           (uint32_t)Emm_CurRaw(idx)*4U < (uint32_t)a->param.sl_ma*3U;
}

void Crane_Service(uint32_t now, uint32_t pc_age)
{
    for (uint8_t i=EMM_CRANE_LIFT; i<=EMM_CRANE_EXT; ++i) {
        Axis *a=axis(i);
        service_query(a,i,now);
        if (a->abort_pending) {
            if (now-a->abort_at>=180) {
                request_stop(a,i,a->state);
                (void)Emm_StopIdx(i);
            }
            continue;
        }
        if (!active(a)) {
            if (now-a->pos_at>400 || now-a->read_at>READ_VALID_MS) a->valid=0;
            continue;
        }
        uint32_t elapsed=now-a->started;
        a->elapsed=(elapsed>65535U) ? 65535U : (uint16_t)elapsed;
        if (fast_contact(a)) {
            int rpm=Emm_Rpm(i);
            if (i==EMM_CRANE_EXT) rpm=-rpm;
        /* 撞停瞬间转速会抖到约 -15 rpm，原来的 < -10 会误判成"反转保护"并中断
         * 正常回零；放宽到 -40（仍能抓住真正反向）。 */
        if (rpm>110 || rpm< -40 ||
                (a->slow && now-a->speed_at>=FAST_CONTACT_WAIT_MS && Emm_CurRaw(i)>=a->param.sl_ma)) {
                request_stop(a,i,HOME_PROTECT);continue;
            }
            if (pc_age>=FAST_LINK_MS) {
                request_stop(a,i,HOME_LINK_LOST);continue;
            }
            if (now-a->pos_at>FAST_FEEDBACK_MS || now-a->status_at>FAST_FEEDBACK_MS ||
                now-a->rpm_at>FAST_FEEDBACK_MS || now-a->current_at>FAST_FEEDBACK_MS ||
                Emm_OnlineMaskAll()!=0x3f) {
                request_stop(a,i,HOME_LOST);continue;
            }
            /* 只给已经卸力的退让留时间，不能延长高速搜索行程。 */
            if (elapsed>=FAST_TRAVEL_MS && !wait_for_release(a,i,now)) {
                request_stop(a,i,HOME_TIMEOUT);continue;
            }
        }
        if (pc_age>1000) request_stop(a,i,HOME_LINK_LOST);
        else if (now-a->pos_at>STALE_MS || now-a->status_at>STALE_MS ||
                 now-a->rpm_at>STALE_MS || (a->mode==2 && now-a->current_at>STALE_MS))
            request_stop(a,i,HOME_LOST);
        else if (elapsed>=a->param.o_tm || elapsed>=MAX_HOME_MS)
            request_stop(a,i,HOME_TIMEOUT);
        else if (a->state==HOME_WAIT && elapsed>=400) request_stop(a,i,HOME_NO_START);
        else if (a->mode==2 && (now-a->moved>=NO_PROGRESS_MS ||
                 (a->slow && now-a->speed_at>=NO_PROGRESS_MS)) &&
                 !wait_for_release(a,i,now)) request_stop(a,i,HOME_STUCK);
        else if (a->motor!=0xff && (a->motor&8)) request_stop(a,i,HOME_PROTECT);
    }
}

static void le16(uint8_t *b, uint16_t x)
{
    b[0]=(uint8_t)x;
    b[1]=(uint8_t)(x>>8);
}

void Crane_Diag(uint8_t idx, uint8_t *b)
{
    Axis *a=axis(idx);
    if (!a || !b) return;
    b[0]=a->state;
    b[1]=a->ack;
    b[2]=a->param_state;
    b[3]=a->abort_pending;
    b[4]=a->firmware;
    b[5]=a->motor;
    le16(b+6,a->limit);
    le16(b+8,a->retreat);
    le16(b+10,a->peak);
    le16(b+12,a->stopped_ma);
    le16(b+14,a->elapsed);
}
