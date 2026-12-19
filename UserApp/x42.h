#pragma once
#include "motion.h"

// [实测] 0 禁用，1 只查询，2 四轮。修改模式后重新编译。
#ifndef CAR_MODE
#define CAR_MODE 0
#endif
#define CAR_BITRATE 1000000U
#define PROBE_ID 1
#define WHEEL_IDS 4,1,2,3
#define WHEEL_SIGNS 1,-1,1,-1
// 填写实际毫米数后才允许四轮绑定，直驱轮每转3600个0.1度
#ifndef WHEEL_DIAMETER
#define WHEEL_DIAMETER 0.0f
#define TURN_RADIUS 0.0f
#endif
#define STRAFE_FACTOR 1.0f

int CarCan_Init(void);
int CarCan_Request(uint8_t addr,const uint8_t *data,unsigned len);
void Car_Init(void);
void Car_Update(void);
extern volatile int car_ready, car_status[4], car_command, car_arg, car_timeout;
extern volatile MotionState car_state;
