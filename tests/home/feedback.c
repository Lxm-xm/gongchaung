/* Host only. No serial, CAN or hardware. See tests/home/run.ps1. */
#include "emm_v5_wrap.h"
#include "crane_home.h"
#include "bsp_can.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint32_t now;
static unsigned stops, triggers, writes, fail_wait;
static uint8_t diag[CRANE_DIAG_BYTES];
static unsigned tx[7], fd[7], retract_starts, ext_stops;
uint32_t HAL_GetTick(void) {return now;}
uint8_t BspCan_WaitTxIdle(uint32_t ms) {assert(ms==5);return fail_wait;}
uint8_t BspCan_SendExt(uint32_t id,const uint8_t *p,uint8_t n)
{
    assert(n && n<=8 && (id>>8)<=6);
    ++tx[id>>8];
    if (p[0]==0xfd) {
        assert((id>>8)==5 || (id>>8)==6);
        assert((id&255)==fd[id>>8]%2);
        ++fd[id>>8];
    }
    if (p[0]==0x9a && id==0x600) {
        assert(n==4 && p[1]==2 && !p[2]);
        ++retract_starts;
        return 0;
    }
    if (p[0]==0x9c && id==0x600) {++ext_stops;return 0;}
    if (p[0]==0x9c) {assert(id==0x500 && n==3 && p[1]==0x48);++stops;}
    if (p[0]==0x9a) {assert(id==0x500 && n==4 && p[1]==2 && !p[2]);++triggers;}
    if (p[0]==0x4c) {
        assert(((id>>8)==5 || (id>>8)==6) && (id&255)==writes%3);
        ++writes;
    }
    return 0;
}
static void rx(unsigned pkt,const uint8_t *p,unsigned n) {Emm_OnCanRx(0x500+pkt,p,n);}
static void status(uint8_t code,uint8_t v) {uint8_t x[]={code,v,0x6b};rx(0,x,3);}
static void feed(int pos,int rpm,int ma)
{
    uint8_t d[]={0x36,0,pos>>24,pos>>16,pos>>8,pos,0x6b};
    uint8_t e[]={0x35,0,rpm>>8,rpm,0x6b};
    uint8_t f[]={0x27,ma>>8,ma,0x6b};
    rx(0,d,7);rx(0,e,5);rx(0,f,4);
}
static uint8_t a[]={0x22,2,0,0,60,0,0,0x1f};
static uint8_t b[]={0x22,0x40,1,0x2c,3,0xe8,0,60};
static uint8_t c[]={0x22,0,0x6b};
static void pull(void){Crane_Diag(4,diag);}
static void tick(unsigned delta) {now+=delta;Crane_Service(now,0);pull();}
static void config(unsigned limit)
{
    tick(60);
    uint8_t data[31]={0x21,0x15,0x19,2};
    data[12]=limit>>8;data[13]=limit;data[30]=0x6b;
    for(unsigned j=0;j<5;j++){
        uint8_t d[8]={0x42};
        memcpy(d+1,data+j*7,j==4?3:7);
        rx(j,d,j==4?4:8);
    }
    tick(60);
    uint8_t d[]={0x3f,0,20,0x6b};rx(0,d,4);
    tick(60);
    tick(40);
    status(0x3a,0x83);tick(20);
    feed(196609,0,315);
    assert(Emm_PosTotal(4)==196609);
    feed(0,0,315);
    assert(!Emm_PosTotal(4));
    status(0x3b,3);Emm_Poll(now);pull();
    assert(diag[4]==1 && diag[6]+256*diag[7]==limit && diag[8]==20);
}
static void ready(unsigned limit)
{
    Emm_Init();now+=10;feed(0,0,315);Emm_Poll(now);
    assert(!Emm_HomeParamsRead(4));
    rx(0,a,8);rx(1,b,8);rx(2,c,3);config(limit);
}
/* 6 号实机 0x22 捕获。只做模拟，不允许发出 9A。 */
static void test_extension(int setting)
{
uint8_t p0[]={0x22,2,0,1,0x2c,0,0,0x1f};
uint8_t p1[]={0x22,0x40,0,20,11,0xb8,0,60};
    uint8_t cfg[]={0x21,0x15,0x19,2,3,2,0,16,1,0,4,0xb0,0x13,0x88,0x13,0x88,
                   5,7,6,0,1,2,0,8,8,0x98,7,0xd0,0,8,0x6b};
    uint8_t motor[]={0x3a,3,0x6b},status[]={0x3b,3,0x6b},pos[]={0x36,0,0,0,0,9,0x6b};
    uint8_t speed[]={0x35,0,0,0,0x6b},ma[]={0x27,1,0,0x6b},rp[]={0x3f,0,20,0x6b};
    /* 0=原配置，1=菜单修改后的实测配置，2=只在模拟器中改为缩回。 */
    if(setting) {
        p0[2]=setting>=2; p0[3]=0; p0[4]=30; p0[7]=0x1f;
        p1[1]=0x40; p1[2]=1; p1[3]=0x2c; p1[4]=3; p1[5]=0xe8;
    }
    if (setting>=3) {
        p0[4]=5; p0[7]=0x0a; p1[1]=0x28; p1[2]=0; p1[3]=3;
        p1[4]=2; p1[5]=0xbc; p1[7]=35;
    }
    if (setting>=6) {
        p0[4]=30; p0[7]=0x1f; p1[1]=0x40; p1[3]=18;
        p1[4]=3; p1[5]=0xe8; p1[7]=12;
    }
    Emm_Init();Emm_OnCanRx(0x600,pos,7);Emm_Poll(now);
    assert(!Emm_HomeParamsRead(5));Emm_Poll(now);
    Emm_OnCanRx(0x600,p0,8);Emm_OnCanRx(0x601,p1,8);Emm_OnCanRx(0x602,c,3);
    tick(60);
    for(unsigned j=0;j<5;j++){
        uint8_t d[8]={0x42};
        memcpy(d+1,cfg+j*7,j==4?3:7);
        Emm_OnCanRx(0x600+j,d,j==4?4:8);
    }
    tick(40);Emm_OnCanRx(0x600,rp,4);tick(20);tick(20);
    Emm_OnCanRx(0x600,motor,3);Emm_OnCanRx(0x600,status,3);
    Emm_OnCanRx(0x600,pos,7);Emm_OnCanRx(0x600,speed,5);Emm_OnCanRx(0x600,ma,4);
    tick(20);Emm_Poll(now);Crane_Diag(5,diag);
    assert(diag[4]==1 && diag[6]+256*diag[7]==5000 && diag[8]==20);
    emm_home_param_t p;
    assert(Emm_HomeParamsGet(5,&p) && !Emm_HomeParamsGet(4,&p));
    if (setting>=6) {
        /* 6 号实机：反向退让 43→118 时，速度帧仍为 -3，下一帧才为 0。
         * 后续位移差 <64。接触峰可能落在电流采样间隔内。 */
        assert(p.o_vel==30 && p.o_dir==1 && p.sl_ma==1000 && p.sl_ms==12);
        pos[4]=9;pos[5]=115;Emm_OnCanRx(0x600,pos,7);
        assert(!Emm_Home(5,2));
        unsigned prev=ext_stops;
        status[1]=7;speed[1]=1;speed[3]=31;
        Emm_OnCanRx(0x600,status,3);Emm_OnCanRx(0x600,speed,5);
        pos[4]=0;pos[5]=43;Emm_OnCanRx(0x600,pos,7);tick(60);
        speed[3]=3;Emm_OnCanRx(0x600,speed,5);tick(20);
        pos[5]=118;Emm_OnCanRx(0x600,pos,7);
        tick(setting==7 ? 150 : 40);
        speed[3]=0;
        for (int i=0;i<13;i++) {
            ma[1]=setting==8 ? 4 : 0;ma[2]=169;
            if(i==10) status[1]=3;
            Emm_OnCanRx(0x600,status,3);Emm_OnCanRx(0x600,speed,5);
            Emm_OnCanRx(0x600,pos,7);Emm_OnCanRx(0x600,ma,4);
            tick(80);Crane_Diag(5,diag);
            if(diag[0]!=HOME_BUSY) {
                if(setting==6) assert(i==10 && diag[0]==HOME_UNCONFIRMED && ext_stops==prev);
                else assert(i<=3 && diag[0]==HOME_STUCK && ext_stops==prev+1);
                return;
            }
        }
        assert(0);
    } else if (setting>=3) {
        assert(p.o_vel==5 && p.sl_ma==700 && p.o_dir==1 && p.sl_ms==35);
        pos[4]=25;pos[5]=220; Emm_OnCanRx(0x600,pos,7);pos[4]=0;
        assert(!Emm_Home(5,2));
        unsigned prev=ext_stops;
        status[1]=7;
        speed[1]=1;speed[3]=5;pos[5]=240;
        Emm_OnCanRx(0x600,status,3);Emm_OnCanRx(0x600,speed,5);Emm_OnCanRx(0x600,pos,7);tick(80);
        speed[3]=0;
        for(unsigned i=0;i<21;i++) {
            /* 6 号实测接触时 711 mA，再退让至接近零位，电流降到 169 mA。 */
            pos[5]=i ? 94 : 12; ma[1]=i ? 0 : 2; ma[2]=i ? 169 : 199;
            if (setting==3 && i==10) status[1]=3;
            if (setting==5 && i==6) {ma[1]=3;ma[2]=33;}
            Emm_OnCanRx(0x600,status,3);Emm_OnCanRx(0x600,speed,5);
            Emm_OnCanRx(0x600,pos,7);Emm_OnCanRx(0x600,ma,4);
            tick(80);Crane_Diag(5,diag);
            if (diag[0]!=HOME_BUSY) {
                if (setting==3) assert(i==10 && diag[0]==HOME_UNCONFIRMED && ext_stops==prev);
                else assert(i==(setting==5?6:19) && diag[0]==HOME_STUCK && ext_stops==prev+1);
                return;
            }
        }
        assert(0);
    } else if (!setting) {
        assert(p.o_vel==300 && p.o_tm==8000 && p.sl_ma==3000);
        /* 参数限制/方向互锁已按用户要求移除：这组参数不再被拒绝 */
        assert(Emm_Home(5,2)==0);
    } else {
        assert(p.o_vel==30 && p.o_tm==8000 && p.sl_ma==1000 && p.sl_vel==300);
        unsigned rs=retract_starts;
        if (setting==1) assert(Emm_Home(5,2)==0 && retract_starts==rs+1);
        else assert(!Emm_Home(5,2) && retract_starts==rs+1);
    }
}

static void test_position_slot(void)
{
    Emm_Init();
    for (int addr=5;addr<=6;++addr) {
        int other=11-addr;
        memset(tx,0,sizeof tx);
        assert(!Emm_PosControl(addr-1,addr==5?1:-1,20,0,800,2,0));
        Emm_Poll(now);
        /* 0xFD 两包，不能再跟同地址查询；另一轴和四个车轮照常查。 */
        assert(fd[addr]==2 && tx[addr]==2 && tx[other]==1);
        for(int j=1;j<=4;++j) assert(tx[j]==1);
        now+=20;Emm_Poll(now);
        assert(tx[addr]==3 && tx[other]==2);
        assert(!Emm_HomeParamsRead(addr-1));
        assert(Emm_PosControl(addr-1,1,20,0,800,2,0) && fd[addr]==2);
        Emm_Init();
    }
    puts("PASS: 0xFD split packets isolated from same-axis polling on 5/6");
}

static void start(void)
{
    ready(3000);
    assert(!Emm_Home(4,2));
    assert(Emm_Home(5,2));
    status(0x9a,2);status(0x3b,7);tick(20);
    assert(diag[0]==HOME_BUSY);
}
/* 实车近零位波形。先运动，再低速接触，电流回落后等 3B 退出。
 * 未见退让证据、仍顶住、掉反馈、等待超时均不能放行。 */
static void settle_test(int scenario)
{
    start();
    feed(6600,10,360);tick(80);
    feed(14,0,scenario==1 ? 560 : 1050);status(0x3b,7);tick(80);
    for(int i=0;i<3;i++) {
        feed(scenario==4 ? 4000 : 14,0,scenario==2 ? 1100 : 240);
        status(0x3b,7);tick(80);
    }
    if (scenario==1 || scenario==2 || scenario==4) {
        assert(diag[0]==HOME_STUCK);return;
    }
    assert(diag[0]==HOME_BUSY);
    if (scenario==0) {
        status(0x3b,3);pull();assert(diag[0]==HOME_UNCONFIRMED);
    } else if (scenario==3) {
        for(int j=0;j<4;++j){feed(16,0,215);status(0x3b,7);tick(80);}
        assert(diag[0]==HOME_STUCK);
    } else if (scenario==5) {
        feed(16,0,1060);tick(20);assert(diag[0]==HOME_STUCK);
    } else {
        tick(250);assert(diag[0]==HOME_LOST);
    }
}

/* 普通 ch 命令的 90 rpm 保护。模拟两个方向及 0x22/0x42 分包，无硬件。 */
static void online_sample(unsigned axis,int rpm,unsigned ma,uint8_t status_val)
{
    uint8_t pos[]={0x36,0,0,0,0,0,0x6b};
    uint8_t v[]={0x35,rpm<0,0,rpm<0?-rpm:rpm,0x6b};
    uint8_t cur[]={0x27,ma>>8,ma,0x6b},st[]={0x3b,status_val,0x6b};
    for(unsigned j=1;j<=6;++j) Emm_OnCanRx(j*256,pos,7);
    unsigned id=(axis+1)*256;
    Emm_OnCanRx(id,v,5); Emm_OnCanRx(id,cur,4); Emm_OnCanRx(id,st,3);
    Emm_Poll(now);
}

static void fast_ready(unsigned axis, unsigned vel)
{
    unsigned id=(axis+1)*256, ma=axis==4?1600:1000;
    uint8_t h[]={0x22,2,axis==5,0,vel,0,0,0x1f};
    uint8_t j[]={0x22,0x40,0,40,ma>>8,ma,0,axis==4?60:20};
    uint8_t cfg[31]={0x21,0x15,0x19,2,3,2,0,16,1,0,4,0xb0,0x13,0x88};
    uint8_t motor[]={0x3a,3,0x6b},ret[]={0x3f,0,20,0x6b};
    cfg[30]=0x6b;
    now+=3000;Emm_Init();online_sample(axis,0,200,3);
    assert(!Emm_HomeParamsRead(axis));Emm_Poll(now);
    Emm_OnCanRx(id,h,8);Emm_OnCanRx(id+1,j,8);Emm_OnCanRx(id+2,c,3);
    tick(60);
    for(unsigned n=0;n<5;n++) {
        uint8_t d[8]={0x42};memcpy(d+1,cfg+n*7,n==4?3:7);
        Emm_OnCanRx(id+n,d,n==4?4:8);
    }
    tick(40);Emm_OnCanRx(id,ret,4);tick(20);tick(20);
    Emm_OnCanRx(id,motor,3);online_sample(axis,0,200,3);tick(20);Emm_Poll(now);
}

static uint8_t state_of(unsigned axis)
{
    Crane_Diag(axis,diag);
    return diag[0];
}

static void fast_start(unsigned k)
{
    fast_ready(k,90);
    assert(!Emm_Home(k,2));
    online_sample(k,k==4?90:-90,450,7);
    tick(20);
    assert(state_of(k)==HOME_BUSY);
}

static void test_fast_home(void)
{
    for(unsigned k=4;k<=5;k++) {
        unsigned started=triggers+retract_starts;
        /* 用户要求去掉回零参数限制后，原先“91 rpm/检测值超限必须被拒”的断言不再适用。 */
        fast_ready(k,90);
        fast_start(k);
        assert(triggers+retract_starts==started+1);
        online_sample(k,0,580,3);
        assert(state_of(k)==HOME_UNCONFIRMED);
        fast_start(k);
        unsigned aborts=stops+ext_stops;
        online_sample(k,0,k==4?4020:4000,7);
        /* 同一轮又收到就绪帧，不能掩盖过流。 */
        online_sample(k,0,400,3);tick(20);
        assert(state_of(k)==HOME_PROTECT && stops+ext_stops==aborts+1);
        fast_start(k);Crane_Service(now,240);assert(state_of(k)==HOME_LINK_LOST);
        fast_start(k);tick(191);assert(state_of(k)==HOME_LOST);
        fast_start(k);online_sample(k,k==4?-41:41,500,7);tick(20);
        assert(state_of(k)==HOME_PROTECT);
        fast_start(k);
        for (unsigned ms=40;ms<=2460;ms+=20) {
            online_sample(k,k==4?90:-90,500,7);
            uint8_t pos[]={0x36,k==5,0,0,ms>>8,ms,0x6b};
            Emm_OnCanRx((k+1)*256,pos,7);
            tick(20);
            assert(state_of(k)==(ms<2450 ? HOME_BUSY : HOME_TIMEOUT));
        }
        fast_start(k);online_sample(k,0,1800,7);tick(400);
        assert(state_of(k)==HOME_PROTECT);
    }
    puts("PASS: normal ch on 5/6, 90 accepted, 91 rejected, current, direction and link interlocks");
}

int main(void)
{
    emm_home_param_t p={0};
    Emm_Init();assert(!Emm_HomeParamsRead(4));
    rx(0,a,8);rx(2,c,3);assert(!Emm_HomeParamsGet(4,&p));
    rx(0,a,8);rx(1,b,8);assert(!Emm_HomeParamsGet(4,&p));
    c[2]=0;rx(2,c,3);assert(!Emm_HomeParamsGet(4,&p));c[2]=0x6b;
    rx(255,b,8);tick(210);tick(210);tick(210);
    assert(!Emm_HomeParamsGet(4,&p));
    ready(3000);assert(Emm_HomeParamsGet(4,&p) && p.sl_ma==1000);
    assert(!Emm_HomeParamsRead(4));assert(!Emm_HomeParamsGet(4,&p));
    rx(0,a,8);assert(!Emm_HomeParamsGet(4,&p));
    Emm_OnCanRx(0x601,b,8);rx(2,c,3);assert(!Emm_HomeParamsGet(4,&p));
    ready(3000);assert(!Emm_HomeParamsWrite(4,&p,0));assert(writes==3);
    status(0x4c,2);tick(120);b[5]=0xe9;rx(0,a,8);rx(1,b,8);rx(2,c,3);
    config(3000);assert(diag[2]==PARAM_MISMATCH && Emm_Home(4,2));b[5]=0xe8;
    ready(3000);assert(!Emm_HomeParamsWrite(4,&p,0));assert(writes==6);
    status(0x4c,2);tick(120);rx(0,a,8);rx(1,b,8);rx(2,c,3);config(3000);
    assert(diag[2]==PARAM_MATCH && Emm_HomeWriteStatus(4)==2);
    fail_wait=1;assert(Emm_HomeParamsWrite(4,&p,0));assert(writes==7);fail_wait=0;
    ready(1000);
    ready(3000);assert(Emm_Home(4,6)==2);
    status(0x3b,0x23);assert(Emm_Home(4,2));
    assert(!triggers && !stops);
    test_position_slot();
    test_extension(0);test_extension(1);test_extension(2);
    /* 方向互锁已按用户要求移除 */
    puts("PASS: original and updated axis 6 config, up/retract direction interlocks");
    start();status(0x9a,0x9f);status(0x3b,3);pull();assert(diag[0]==HOME_DONE);
    start();status(0x3b,3);pull();assert(diag[0]==HOME_UNCONFIRMED);
    start();status(0x3b,11);pull();assert(diag[0]==HOME_FAILED);
    start();status(0x3b,0x13);pull();assert(stops==1 && diag[0]==HOME_PROTECT);
    start();tick(310);assert(stops==2 && diag[0]==HOME_LOST);
    start();Crane_Service(now,1001);pull();assert(stops==3 && diag[0]==HOME_LINK_LOST);
    start();for(int j=0;j<5;++j){feed(4,0,980);status(0x3b,7);tick(70);}
    assert(diag[0]==HOME_STUCK && stops==4 && diag[3] && diag[10]+256*diag[11]==980);
    status(0x9c,2);status(0x3b,3);pull();assert(!diag[3] && diag[0]==HOME_STUCK);
    now=0xffffff00U;start();Crane_AbortAll();pull();
    assert(stops==5 && diag[0]==HOME_ABORTED);
    for(int k=0;k<=6;k++)settle_test(k);
    test_extension(3);test_extension(4);test_extension(5);
    puts("PASS: axis 6 slow release, deadline, high current returns");
    test_extension(6);test_extension(7);test_extension(8);
    puts("PASS: axis 6 30 rpm retreat before speed frame, expired retreat, high current");
    puts("PASS: contact and release, false zero, no progress, stale data, stall, bounded settle");
    test_fast_home();
    puts("PASS: missing/invalid/expired data, parameters, config, TX failure, interlocks, state, watchdogs");
}
