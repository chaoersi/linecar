#include "x42.h"
#include "line_sensor.h"
#include <assert.h>
#include <stdio.h>
volatile LfSample lf[3];
static unsigned now, flags=3, synced, moves, stops, speeds, fail;
uint32_t HAL_GetTick(void){return now;}
int CarCan_Init(void){return 1;}
int CarCan_Request(uint8_t id,const uint8_t *d,unsigned len){
    assert(d[len-1]==0x6B);
    switch(d[0]){
    case 0x3A: assert(len==2); return flags;
    case 0xFD:
        assert(len==15 && d[12]==2 && d[13]==1);
        assert(d[1]==(id==1 || id==3));
        assert(d[10]==4 && d[11]==0x7A);
        moves++; return id==fail?-1:2;
    case 0xFF: assert(!id && d[1]==0x66); synced++; return 0;
    case 0xFE: stops++;return id?2:0;
    case 0xF6: assert(len==8 && d[5]==180 && d[6]==1); speeds++;return 2;
    default: assert(0);return -1;
    }
}
int main(void){
    Car_Init();assert(car_ready==2 && !moves);
    car_arg=60;car_command=1;Car_Update();
    assert(moves==4 && synced==1);
    for(int i=0;i<4;i++){now+=10;Car_Update();assert(car_state==MOTION_RUNNING);}
    flags=1;now+=10;Car_Update();flags=3;
    for(int i=0;i<3;i++){now+=10;Car_Update();}
    assert(car_state==MOTION_DONE && stops==5);
    car_command=4;lf[0].status=LF_OK;lf[0].last_good_ms=now;
    lf[0].line=line_decode(24,0,1);Car_Update();lf[0].good++;Car_Update();
    assert(speeds==4 && synced==2);
    car_command=-1;Car_Update();assert(stops==10);
    fail=2;car_command=1;Car_Update();
    assert(car_state==MOTION_FAULT && synced==2 && stops==15);
    puts("X42 PASS");
}
