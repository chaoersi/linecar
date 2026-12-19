#include "motion.h"
#include "line_sensor.h"
#include <assert.h>
#include <stdio.h>
volatile LfSample lf[3];
static Wheels w;
static int ack, stops;
static uint32_t tick(void){return 0;}
static int send_wheels(Wheels v){w=v;return 1;}
static int feedback(void){return ack;}
static int stop(void){++stops;return 1;}
static MotionState frame(int mask,int left,int right){
    int m[]={mask,left,right};
    for(int i=0;i<3;i++){
        lf[i].status=LF_OK;
        lf[i].good++;
        lf[i].line=line_decode(m[i],false,true);
    }
    return Motion_Update(1);
}
int main(void){
    Motion_Init();
    assert(Motion_Drive(5,50)==MOTION_REJECTED);
    MotionPort p={tick,send_wheels,send_wheels,feedback,stop,10,100,1};
    assert(Motion_Bind(&p));
    assert(Motion_Drive(-5,50)==MOTION_RUNNING && w.fl==-50 && w.rr==-50);
    assert(Motion_Turn(90,50)==MOTION_REJECTED);
    ack=1;
    assert(Motion_Update(1)==MOTION_DONE && stops==1);
    assert(Motion_Strafe(5,50)==MOTION_RUNNING && w.fl==-50 && w.fr==50 && w.rl==50 && w.rr==-50);
    Motion_Update(1);
    assert(Motion_Turn(90,50)==MOTION_RUNNING && w.fl==-1571 && w.fr==1571);
    Motion_Update(1);
    assert(Motion_MoveCounts(4,-5,50)==MOTION_RUNNING && w.rl==4 && w.rr==-5);
    assert(Motion_Update(50)==MOTION_TIMEOUT);
    Motion_Stop();
    ack=0;
    for(int i=0;i<5;i++){
        if(i==0) Motion_ToCross(100);
        else if(i<=2) Motion_ToSideLine(i-1,100);
        else Motion_TurnToLine(i-3,100);
        int normal=i>=3?0:24;
        int target=i==0?255:24;
        for(int j=0;j<4;j++) assert(frame(target,i==1,i==2)==MOTION_RUNNING);
        frame(normal,0,0); frame(normal,0,0);
        frame(target,i==1,i==2);
        for(int j=0;j<5;j++) assert(Motion_Update(1)==MOTION_RUNNING);
        assert(frame(target,i==1,i==2)==MOTION_RUNNING);
        assert(frame(target,i==1,i==2)==MOTION_DONE);
    }
    Motion_ToCross(100);
    assert(frame(0,0,0)==MOTION_FAULT);
    Motion_Stop();
    Motion_ToCross(100);
    assert(Motion_Update(61)==MOTION_FAULT);
    Motion_Stop();
    Motion_Drive(1,100);
    ack=-1;
    assert(Motion_Update(1)==MOTION_FAULT);
    puts("motion tests PASS");
}
