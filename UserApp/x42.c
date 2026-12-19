// [新增] X42S X固件 自由协议 6B，命令应答开启。无自动使能。
#include "x42.h"
extern uint32_t HAL_GetTick(void);
volatile int car_ready, car_status[4]={-1,-1,-1,-1}, car_command, car_arg, car_timeout=3000;
volatile MotionState car_state;
static const uint8_t ids[4]={WHEEL_IDS};
static const int signs[4]={WHEEL_SIGNS};
static uint32_t last_check;
static int positioning, confirmed, seen_busy, required, streaming;

static int status(uint8_t id)
{
    const uint8_t query[]={0x3A,0x6B};
    return CarCan_Request(id,query,sizeof query);
}

static int check_all(void)
{
    int arrived=1;
    for (int i=0;i<4;i++) {
        int s=car_status[i]=status(ids[i]);
        if (s<0 || (s&0x0D)!=1) return -1;
        if (!(s&2)) arrived=0;
    }
    return arrived;
}

static int stop_all(void)
{
    const uint8_t cmd[]={0xFE,0x98,0,0x6B};
    CarCan_Request(0,cmd,sizeof cmd);
    int ok=1;
    for (int i=0;i<4;i++)
        if (CarCan_Request(ids[i],cmd,sizeof cmd)!=2) ok=0;
    positioning=confirmed=streaming=0;
    if (!ok) car_ready=0;
    return ok;
}

static int submit(Wheels w,int position)
{
    int32_t v[]={w.fl,w.fr,w.rl,w.rr};
    if (car_ready!=2 || (!streaming && check_all()<0)) return 0;
    required=seen_busy=0;
    for (int i=0;i<4;i++) {
        uint32_t n=v[i]<0 ? 0U-(uint32_t)v[i] : (uint32_t)v[i];
        uint8_t dir=(v[i]<0) != (signs[i]<0);
        if (n) required |= 1<<i;
        // 100 RPM/s，位置最高20 RPM，模式02相对实时位置，缓存等待同步
        uint8_t move[]={0xFD,dir,0,100,0,100,0,200,n>>24,n>>16,n>>8,n,2,1,0x6B};
        unsigned rpm10=n*10U;
        uint8_t speed[]={0xF6,dir,0,100,rpm10>>8,rpm10,1,0x6B};
        if (!position && n>35) return 0;
        int ack=position ? CarCan_Request(ids[i],move,sizeof move)
                         : CarCan_Request(ids[i],speed,sizeof speed);
        if (ack!=2) return 0;
    }
    const uint8_t sync[]={0xFF,0x66,0x6B};
    if (CarCan_Request(0,sync,sizeof sync)<0) return 0;
    positioning=position;
    streaming=!position;
    confirmed=0;
    if (position) last_check=HAL_GetTick();
    return 1;
}

static int move(Wheels w){return submit(w,1);}
static int speed(Wheels w){return submit(w,0);}
static int feedback(void)
{
    if (!car_ready) return -1;
    uint32_t now=HAL_GetTick();
    if (now-last_check<(positioning ? 8U : 25U)) return 0;
    last_check=now;
    int s=check_all();
    if (s<0) return -1;
    for (int i=0;i<4;i++)
        if (!(car_status[i]&2)) seen_busy |= 1<<i;
    if (!positioning || !s || (seen_busy & required)!=required) { confirmed=0; return 0; }
    return ++confirmed>=3;
}

void Car_Init(void)
{
    Motion_Init();
    car_ready=car_command=0;
    if (CAR_MODE==0 || !CarCan_Init()) return;
    if (CAR_MODE==1) { car_ready=1; return; }
    if (CAR_MODE!=2 || WHEEL_DIAMETER<=0 || TURN_RADIUS<=0) return;
    for (int i=0;i<4;i++) {
        if (!ids[i] || (signs[i]!=1 && signs[i]!=-1)) return;
        for (int j=0;j<i;j++) if (ids[i]==ids[j]) return;
    }
    MotionPort p={HAL_GetTick,move,speed,feedback,
        stop_all,3600.0f/(3.14159265f*WHEEL_DIAMETER),TURN_RADIUS,STRAFE_FACTOR};
    if (check_all()>=0 && Motion_Bind(&p)) car_ready=2;
}

void Car_Update(void)
{
    if (CAR_MODE==1 && car_ready && HAL_GetTick()-last_check>=500) {
        last_check=HAL_GetTick();
        car_status[0]=status(PROBE_ID);
    }
    int cmd=car_command;
    car_command=0;
    if (cmd==-1) Motion_Stop();
    car_state=Motion_Update(HAL_GetTick());
    if (cmd<=0 || car_ready!=2 || (car_state!=MOTION_IDLE && car_state!=MOTION_DONE)) return;
    int arg=car_arg, ms=car_timeout;
    if (ms<=0 || ms>30000) return;
    switch(cmd) {
    case 1: car_state=Motion_Drive(arg,ms); break;
    case 2: car_state=Motion_Strafe(arg,ms); break;
    case 3: if (arg>=-360 && arg<=360) car_state=Motion_Turn(arg,ms); break;
    case 4: car_state=Motion_ToCross(ms); break;
    case 5: car_state=Motion_ToSideLine(arg<0?SIDE_RIGHT:SIDE_LEFT,ms); break;
    case 6: car_state=Motion_TurnToLine(arg<0?SIDE_RIGHT:SIDE_LEFT,ms); break;
    }
}
