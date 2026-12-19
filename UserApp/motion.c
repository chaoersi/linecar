// [新增] 非阻塞动作层，所有调用都在主循环中进行
#include "motion.h"
#include "line_sensor.h"

typedef enum { POSITION, CROSS, SIDE, SEEK } Action;
static MotionPort motor;
static MotionState state;
static Action action;
static MotionSide side;
static uint32_t started, limit, last_frame;
static unsigned hits;
static bool armed;

static MotionState finish(MotionState result)
{
    if (motor.stop && !motor.stop()) result = MOTION_FAULT;
    state = result;
    return state;
}

void Motion_Stop(void) { finish(MOTION_IDLE); }
void Motion_Init(void) { Motion_Stop(); }

int Motion_Bind(const MotionPort *p)
{
    if (state != MOTION_IDLE || !p || !p->tick || !p->move || !p->speed ||
        !p->feedback || !p->stop || !(p->counts_per_mm > 0) ||
        !(p->turn_radius_mm > 0) || !(p->strafe_factor > 0)) return 0;
    motor = *p;
    return 1;
}

static MotionState begin(Action a, MotionSide dir, uint32_t ms)
{
    if (!motor.tick || !ms || state == MOTION_RUNNING || state == MOTION_FAULT ||
        state == MOTION_TIMEOUT || (dir != SIDE_LEFT && dir != SIDE_RIGHT))
        return MOTION_REJECTED;
    action = a;
    side = dir;
    started = motor.tick();
    limit = ms;
    hits = 0;
    armed = false;
    last_frame = lf[a == SIDE ? 1 + dir : 0].good;
    state = MOTION_RUNNING;
    return state;
}

static MotionState position(Wheels w, uint32_t ms)
{
    if (!(w.fl || w.fr || w.rl || w.rr)) return MOTION_REJECTED;
    if (begin(POSITION, SIDE_LEFT, ms) != MOTION_RUNNING) return MOTION_REJECTED;
    return motor.move(w) ? state : finish(MOTION_FAULT);
}

MotionState Motion_MoveCounts(int32_t l, int32_t r, uint32_t ms)
{
    return position((Wheels){l,r,l,r}, ms);
}

// [实测] X型麦轮，正方向均按轮子向前滚动定义
static MotionState travel(float counts, int left, int right, int rear_left, int rear_right, uint32_t ms)
{
    if (!(counts > -2147483648.0f && counts < 2147483648.0f)) return MOTION_REJECTED;
    int32_t n = (int32_t)(counts + (counts < 0 ? -0.5f : 0.5f));
    return position((Wheels){left*n,right*n,rear_left*n,rear_right*n}, ms);
}

MotionState Motion_Drive(int32_t mm, uint32_t ms)
{
    return travel(mm * motor.counts_per_mm, 1,1,1,1, ms);
}

MotionState Motion_Strafe(int32_t mm, uint32_t ms)
{
    return travel(mm * motor.counts_per_mm * motor.strafe_factor, -1,1,1,-1, ms);
}

MotionState Motion_Turn(int16_t degrees, uint32_t ms)
{
    return travel(degrees * 0.017453293f * motor.turn_radius_mm * motor.counts_per_mm,
                  -1,1,-1,1, ms);
}

MotionState Motion_ToCross(uint32_t ms) { return begin(CROSS, SIDE_LEFT, ms); }
MotionState Motion_ToSideLine(MotionSide s, uint32_t ms) { return begin(SIDE,s,ms); }
MotionState Motion_TurnToLine(MotionSide s, uint32_t ms) { return begin(SEEK,s,ms); }

static bool fresh(unsigned i, uint32_t now)
{
    return lf[i].status == LF_OK && now - lf[i].last_good_ms <= 60U;
}

MotionState Motion_Update(uint32_t now)
{
    if (state != MOTION_RUNNING) return state;
    if (now - started >= limit) return finish(MOTION_TIMEOUT);
    int feedback = motor.feedback();
    if (feedback < 0) return finish(MOTION_FAULT);
    if (action == POSITION) return feedback == 1 ? finish(MOTION_DONE) : state;

    // [实测] LF1车头，LF2左，LF3右。每个采样只统计一次
    unsigned i = action == SIDE ? 1 + side : 0;
    if (!fresh(0,now) || !fresh(i,now)) return finish(MOTION_FAULT);
    if (last_frame == lf[i].good) return state;
    last_frame = lf[i].good;
    Line front = lf[0].line;
    bool event = action == CROSS ? front.state == LINE_WIDE :
                 action == SIDE ? lf[i].line.white_mask != 0 :
                 (front.white_mask & 0x18) != 0;

    // 连续两帧离开起始标志，之后连续三帧确认新标志
    if (!armed) {
        hits = event ? 0 : hits + 1;
        if (hits >= 2) { armed = true; hits = 0; }
    } else {
        hits = event ? hits + 1 : 0;
        if (hits >= 3) return finish(MOTION_DONE);
    }

    // [实测] 首轮的转速和比例系数均需台架标定
    int base = 0, correction;
    if (action == SEEK) {
        correction = side == SIDE_LEFT ? -10 : 10;
    } else {
        if (front.state != LINE_TRACK && front.state != LINE_WIDE)
            return finish(MOTION_FAULT);
        base = 18;
        correction = front.state == LINE_TRACK ? 2 * front.error : 0;
    }
    int l = base + correction, r = base - correction;
    return motor.speed((Wheels){l,r,l,r}) ? state : finish(MOTION_FAULT);
}
