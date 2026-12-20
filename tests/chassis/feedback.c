/* Host build from the project root:
 * gcc -std=c11 -Itests/chassis -Itests/imu -Iapp -Ibsp -Ilink tests/chassis/feedback.c app/chassis.c app/odom.c app/nav.c bsp/emm_v5.c bsp/emm_v5_wrap.c bsp/crane_home.c -lm -o feedback
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "chassis.h"
#include "bsp_can.h"
#include "emm_v5_wrap.h"
#include "frame.h"
#include "imu.h"
#include "nav.h"
#include "odom.h"

/* Index by physical CAN address. Do not derive the test wiring from s_node. */
static int32_t pos[7];
static int16_t rpm[7];
static unsigned queries[7];
static uint32_t now;
static bool imu_ok, fail_stop;
static float heading;
static unsigned faults, arrivals;

uint8_t BspCan_WaitTxIdle(uint32_t ms) { (void)ms; return 0; }
uint32_t HAL_GetTick(void) { return now; }
bool Imu_Ok(void) { return imu_ok; }
float Imu_YawDeg(void) { return heading; }
uint8_t BspCan_SendExt(uint32_t id, const uint8_t *p, uint8_t len) {
    unsigned addr=id>>8;
    assert(addr<=6 && len>=2 && p[len-1]==0x6b);
    switch(p[0]) {
    case 0x36: {
        assert(addr>=1);
        queries[addr]++;
        int32_t x=pos[addr];
        uint32_t m=(uint32_t)(x<0 ? -x : x);
        uint8_t reply[]={0x36,x<0,m>>24,m>>16,m>>8,m,0x6b};
        Emm_OnCanRx(id,reply,sizeof(reply));
        break;
    }
    case 0x3b: case 0x35: case 0x27: assert(addr==5 || addr==6); break;
    case 0xf3: assert(addr>=1 && addr<=4); break;
    case 0xf6:
        assert(addr>=1 && addr<=4 && len==7);
        rpm[addr]=(p[1] ? -1 : 1)*(p[2]*256+p[3]);
        break;
    case 0xfe:
        assert(addr==0);
        if(fail_stop) return 1;
        for(int i=1;i<=4;i++) rpm[i]=0;
        break;
    default: assert(0);
    }
    return 0;
}
static void event(uint8_t evt, uint8_t arg, uint8_t stage) {
    if (evt == EVT_ARRIVED) arrivals++;
    if (evt == EVT_FAULT) {
        assert(arg == FAULT_HEADING && stage == 2);
        faults++;
    }
}
static void step(void) {
    now += 20;
    Emm_Poll(now);
    Odom_Update();
    Chassis_Update();
}
static void start(float deg) {
    NavPoint_t pt = {.x_mm=1200, .yaw_deg=deg, .flags=1};
    Nav_Clear();
    Chassis_Stop();
    Odom_Init();
    heading = 0;
    imu_ok = true;
    assert(Nav_PushStage(2,&pt,1)==0);
    step();
}
int main(void) {
    Nav_Init();
    Emm_Init();
    for(int k=0;k<8;k++) Emm_Poll(now);
    assert(queries[5]==2 && queries[6]==2 && Emm_OnlineMaskAll()==0x3f);
    Chassis_Init();
    Chassis_SetEventCallback(event);
    start(0);
    assert(rpm[1]<0 && rpm[2]>0 && rpm[3]<0 && rpm[4]>0);
    for (int k=1; k<=4; ++k)
        assert(fabsf(rpm[k]) <= CHASSIS_VMAX_MMPS * 60.0f / (80.0f * 3.14159265f));
    /* Perfect wheel tracking, no IMU errors. */
    for(int i=0;i<500 && !Nav_Empty();i++) {
        for(int k=1;k<=4;k++) pos[k]+=(int32_t)lroundf(rpm[k]*65536.0f/3000.0f);
        step();
        assert(Odom_X()>=0 && fabsf(Odom_Y())<5);
    }
    step();
    printf("straight x=%.1f y=%.1f arrivals=%u\n", Odom_X(), Odom_Y(), arrivals);
    assert(hypotf(1200-Odom_X(), Odom_Y()) < 8.0f && arrivals==1 && Chassis_IsStill());
    /* Close the yaw loop using the real left/right address pairs.
     * Ideal wheel tracking, no slip or CAN delay. Apply a rightward disturbance. */
    start(0);
    heading=-1.7f;
    for(int i=0;i<500 && !Nav_Empty() && !faults;i++) {
        float mm_per_rpm_step = 65536.0f / (275.9f * 3000.0f);
        float right_minus_left = -rpm[1]-rpm[3]-rpm[2]-rpm[4];
        heading += right_minus_left * mm_per_rpm_step * 57.29578f / (4.0f*202.7f);
        for (int k=1;k<=4;k++) pos[k]+=(int32_t)lroundf(rpm[k]*65536.0f/3000.0f);
        step();
    }
    step();
    printf("disturbed x=%.1f y=%.1f yaw=%.2f faults=%u\n",Odom_X(),Odom_Y(),heading,faults);
    assert(hypotf(1200-Odom_X(), Odom_Y()) < 8.0f);
    assert(!faults && arrivals==2 && fabsf(heading)<1 && Chassis_IsStill());
    start(0);
    heading=-5;
    for (int i=0;i<8;i++) step();
    /* Right side = nodes 1 & 3, forward is negative on this side. */
    printf("yaw=-5: right sum=%d left sum=%d\n",-rpm[1]-rpm[3],rpm[2]+rpm[4]);
    assert(-rpm[1]-rpm[3] > rpm[2]+rpm[4]);
    heading=5;
    for (int i=0;i<8;i++) step();
    assert(-rpm[1]-rpm[3] < rpm[2]+rpm[4]);
    heading=-15; step(); assert(!faults);
    fail_stop=true;
    heading=-17.9f; step();
    assert(faults==1 && !Chassis_IsStill());
    fail_stop=false;
    Chassis_Stop();
    assert(Chassis_IsStill() && !rpm[1] && !rpm[2] && !rpm[3] && !rpm[4]);
    start(90);
    for(int i=0;i<12;i++) step();
    assert(faults==1 && rpm[1]<0 && rpm[2]<0 && rpm[3]<0 && rpm[4]<0);
    Chassis_Stop();
    imu_ok=false;
    Odom_Init(); Odom_Update();
    pos[4]-=2759; pos[3]-=2759; pos[2]+=2759; pos[1]+=2759;
    Emm_Poll(now);
    Odom_Update();
    assert(fabsf(Odom_Y()-10)<0.01f && fabsf(Odom_X())<0.01f);
    for(int i=1;i<=4;i++) pos[i]-=2759;
    Emm_Poll(now);
    Odom_Update();
    assert(Odom_YawDeg()>0);
    assert(Emm_PosTotal(0)==pos[4] && Emm_PosTotal(1)==pos[3]);
    assert(Emm_PosTotal(2)==pos[2] && Emm_PosTotal(3)==pos[1]);
    puts("turn, lateral, heading fault, stop retry PASS");
}
