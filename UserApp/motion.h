#ifndef LINE_CAR_MOTION_H
#define LINE_CAR_MOTION_H

#include <stdint.h>

// [新增] 动作层。距离 mm，角度 °，时间 ms。未绑定驱动时禁止运动。
typedef struct { int32_t fl, fr, rl, rr; } Wheels;
typedef struct {
    uint32_t (*tick)(void);
    int (*move)(Wheels counts); // 相对位置，接受返回1，失败返回0
    int (*speed)(Wheels rpm);   // 接受返回1，失败返回0
    int (*feedback)(void);      // -1失联/故障，0运行，1本次位置动作四轮到位
    int (*stop)(void);          // 成功返回1
    float counts_per_mm, turn_radius_mm, strafe_factor;
} MotionPort;
int Motion_Bind(const MotionPort *port);
// 启动函数只提交一次，忙时拒绝新动作。主循环定期调用 Motion_Update。
typedef enum { MOTION_IDLE, MOTION_RUNNING, MOTION_DONE,
               MOTION_TIMEOUT, MOTION_FAULT, MOTION_REJECTED } MotionState;
typedef enum { SIDE_LEFT, SIDE_RIGHT } MotionSide;

void Motion_Init(void);
void Motion_Stop(void);  // 可随时取消
MotionState Motion_Update(uint32_t now_ms);

// 车头巡线前进，检测到新的目标事件后停车
MotionState Motion_ToCross(uint32_t timeout_ms);
MotionState Motion_ToSideLine(MotionSide sensor, uint32_t timeout_ms);
// 正前负后，正左负右，正逆时针负顺时针
MotionState Motion_Drive(int32_t mm, uint32_t timeout_ms);
MotionState Motion_Strafe(int32_t mm, uint32_t timeout_ms);
MotionState Motion_Turn(int16_t degrees, uint32_t timeout_ms);
// 先离开原线，再由车头中间探头确认新线
MotionState Motion_TurnToLine(MotionSide direction, uint32_t timeout_ms);
// 暂定为左右两侧各自的相对编码器计数，车轮向前为正
MotionState Motion_MoveCounts(int32_t left, int32_t right, uint32_t timeout_ms);

#endif
