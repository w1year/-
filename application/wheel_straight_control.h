#ifndef WHEEL_STRAIGHT_CONTROL_H
#define WHEEL_STRAIGHT_CONTROL_H

#include <stdbool.h>
#include <math.h>

#define STRAIGHT_ROLLING_MIN_DPS 12.0f       /* 慢侧最低滚动速度，度/秒 */
#define STRAIGHT_PATH_LOOKAHEAD_DEG 130.0f   /* 横向路径修正的前视距离，以等效轮角表示 */
#define STRAIGHT_PATH_MAX_HEADING_DEG 6.0f   /* 返回估计路径时的最大附加航向角 */

static bool wheel_straight_rolling(float left, float right, float target)
{
    float slow=fminf(left,right), fast=fmaxf(left,right);
    return target!=0.0f && slow>STRAIGHT_ROLLING_MIN_DPS && slow>=.25f*fast;
}

#define STRAIGHT_YAW_TO_WHEEL_DPS 3.0f /* 单侧轮速目标对陀螺仪偏航速率误差的增益 */
#define STRAIGHT_WHEEL_SPEED_KP 2.4f /* 差速误差比例力矩，原始值/(度/秒) */
#define STRAIGHT_WHEEL_SPEED_KI 8.0f /* 差速误差积分增益，原始值/度 */
#define STRAIGHT_WHEEL_SPEED_KD .035f /* 实测差速微分阻尼，原始值/(度/秒²) */
#define STRAIGHT_WHEEL_I_MAX 100.0f /* 差速积分最大原始力矩 */
#define STRAIGHT_WHEEL_D_TAU_S .05f /* 差速微分滤波时间，秒 */
#define STRAIGHT_FAST_WHEEL_YAW_MAX 1100.0f /* 健侧制动所用差动力矩上限，原始值 */
#define STRAIGHT_FAST_WHEEL_BRAKE_MAX 240.0f /* 健侧补充制动请求上限，原始值 */

typedef struct {
    float integral, last_measured_half_difference, filtered_difference_rate;
    bool active;
} wheel_straight_speed_pid_t;

static float wheel_straight_clip(float value, float limit)
{
    return fmaxf(-limit,fminf(limit,value));
}

static void wheel_straight_targets(float mean,float yaw_rate_error,float *left,float *right)
{
    /* 正偏航表示右轮领先。差速目标连续作用于两轮，平均值保持摇杆目标。 */
    float split=STRAIGHT_YAW_TO_WHEEL_DPS*yaw_rate_error;
    *left=mean+split;
    *right=mean-split;
}

static float wheel_straight_speed_pid(wheel_straight_speed_pid_t *state,
    float left_target,float right_target,float left,float right,float budget,float dt)
{
    /* 左右速度误差的差取一半。共同分量由原车速与俯仰串级控制。 */
    float measured_half_difference=.5f*(left-right);
    float error=.5f*((left_target-left)-(right_target-right));
    if (!state->active) {
        state->last_measured_half_difference=measured_half_difference;
        state->active=true;
    }
    float rate=(measured_half_difference-state->last_measured_half_difference)/dt;
    state->last_measured_half_difference=measured_half_difference;
    state->filtered_difference_rate+=dt/(STRAIGHT_WHEEL_D_TAU_S+dt)*(rate-state->filtered_difference_rate);
    float pd=STRAIGHT_WHEEL_SPEED_KP*error-STRAIGHT_WHEEL_SPEED_KD*state->filtered_difference_rate;
    float trial=wheel_straight_clip(state->integral+STRAIGHT_WHEEL_SPEED_KI*error*dt,STRAIGHT_WHEEL_I_MAX);
    if (fabsf(pd+trial)<=budget || (pd+trial)*error<0.0f) state->integral=trial;
    return wheel_straight_clip(pd+state->integral,budget);
}

/* 把轮速目标需要的制动换成差动力矩，保持车体原有的共同平衡力矩。 */
static float wheel_straight_fast_wheel_brake(float left,float right,float left_target,float right_target,
    float yaw_rate_error,float common,float remaining,float yaw_torque,float *brake_request)
{
    *brake_request=0.0f;
    /* 当目标明确要求一侧反转，该侧即使已比另一侧慢，也不能继续给正力矩。 */
    float gap=right-left;
    bool right_reversing=right_target<0.0f && left_target>0.0f;
    bool left_reversing=left_target<0.0f && right_target>0.0f;
    bool reversing=right_reversing || left_reversing;
    bool brake_right=reversing ? right_reversing : gap>=0.0f;
    float direction=brake_right ? 1.0f : -1.0f;
    float wheel_speed=brake_right ? right : left;
    float other_speed=brake_right ? left : right;
    float target=brake_right ? right_target : left_target;
    float excess=wheel_speed-target;
    float brake;
    if (reversing) {
        if (direction*yaw_rate_error<=0.0f || excess<=6.0f) return yaw_torque;
        brake=1.05f*(excess-6.0f);
    }else{
        if (fabsf(gap)<20.0f || wheel_speed<28.0f || other_speed>.80f*wheel_speed || excess<12.0f ||
            direction*yaw_rate_error<3.0f) return yaw_torque;
        brake=1.15f*(excess-12.0f)+.30f*(fabsf(gap)-20.0f);
    }
    brake=fminf(STRAIGHT_FAST_WHEEL_BRAKE_MAX,brake);
    float budget=fminf(remaining,STRAIGHT_FAST_WHEEL_YAW_MAX);
    float needed=fminf(budget,fmaxf(0.0f,common+brake));
    *brake_request=direction*brake;
    return direction*fmaxf(direction*yaw_torque,needed);
}

/* 两轮停住且车身偏航不大时，给少力矩的一侧一定的起步力矩。 */
static float wheel_straight_standstill_mix(float common,float yaw_torque,float left_speed,float right_speed,
    float heading_error,float yaw_rate,float requested_speed)
{
    if (common<=0.0f || requested_speed<12.0f) return yaw_torque;

    float wheel_speed=fmaxf(fabsf(left_speed),fabsf(right_speed));
    float wheel_weight=(20.0f-wheel_speed)/12.0f;
    float heading_weight=(20.0f-fabsf(heading_error))/12.0f;
    /* 小杆量和偏航运动已指向回正时，给近乎静止的另一侧释放更多前进力矩。 */
    if (requested_speed<60.0f && heading_error*yaw_rate<0.0f)
        heading_weight=(22.0f-fabsf(heading_error))/8.0f;
    float gyro_weight=(10.0f-fabsf(yaw_rate))/7.0f;
    float weight=fmaxf(0.0f,fminf(1.0f,fminf(wheel_weight,fminf(heading_weight,gyro_weight))));
    float shared=wheel_straight_clip(yaw_torque,.65f*common);
    return yaw_torque+weight*(shared-yaw_torque);
}

static float wheel_straight_lateral_update(float lateral, float forward_speed,
                                         float heading_error_deg, float dt)
{
    float offset=lateral+forward_speed*sinf(heading_error_deg*.01745329252f)*dt;
    return fmaxf(-STRAIGHT_PATH_LOOKAHEAD_DEG,fminf(STRAIGHT_PATH_LOOKAHEAD_DEG,offset));
}

static float wheel_straight_path_error(float heading_error_deg, float lateral)
{
    float correction=atan2f(lateral,STRAIGHT_PATH_LOOKAHEAD_DEG)*57.295779513f;
    return heading_error_deg+fmaxf(-STRAIGHT_PATH_MAX_HEADING_DEG,
        fminf(STRAIGHT_PATH_MAX_HEADING_DEG,correction));
}

#endif
