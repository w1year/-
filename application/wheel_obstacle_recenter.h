#ifndef WHEEL_OBSTACLE_RECENTER_H
#define WHEEL_OBSTACLE_RECENTER_H

#include "wheel_obstacle_assist.h"

#define WHEEL_RECENTER_MAX_MS 220U /* 每次受扰只允许短时健侧反转 */
#define WHEEL_RECENTER_YAW_BUDGET 480.0f /* 回正允许的差动力矩原值，仍受两轮共同力矩预算约束 */
#define WHEEL_RECENTER_MAX_REVERSE_DPS 42.0f /* 健侧反转的目标轮速上限，度/秒 */

typedef struct {
    unsigned side;
    uint32_t since;
    bool failed,cleared;
} wheel_obstacle_recenter_t;

static unsigned wheel_obstacle_recenter_candidate(const wheel_obstacle_input_t *in)
{
    float gap=in->right_speed-in->left_speed;
    float yaw_error=in->yaw_rate-wheel_straight_yaw_rate_target(in->heading_error);
    if (gap>=35.0f && in->left_speed>=-8.0f && in->left_speed<=.65f*in->right_speed &&
        in->left_command>=80.0f && in->left_current>=65.0f && yaw_error>=12.0f)
        return 1U;
    if (gap<=-35.0f && in->right_speed>=-8.0f && in->right_speed<=.65f*in->left_speed &&
        in->right_command>=80.0f && in->right_current<=-65.0f && yaw_error<=-12.0f)
        return 2U;
    return 0U;
}

static void wheel_obstacle_recenter_update(wheel_obstacle_recenter_t *state, uint32_t now,
    bool enabled, bool safe, const wheel_obstacle_input_t *in)
{
    if (!enabled) {
        *state=(wheel_obstacle_recenter_t){0};
        return;
    }
    state->cleared=false;
    bool heading_recovering=fabsf(in->heading_error)<3.0f ||
        (fabsf(in->heading_error)<12.0f && in->heading_error*in->yaw_rate<0.0f);
    if (fminf(in->left_speed,in->right_speed)>15.0f && fabsf(in->left_speed-in->right_speed)<25.0f &&
        fabsf(in->yaw_rate)<15.0f && heading_recovering) {
        state->cleared=state->side!=0U;
        state->side=0;
        state->failed=false;
        return;
    }
    if (state->side!=0U) {
        if (!safe || (uint32_t)(now-state->since)>=WHEEL_RECENTER_MAX_MS) {
            state->side=0;
            state->failed=true;
        }
        return;
    }
    if (safe && !state->failed) {
        state->side=wheel_obstacle_recenter_candidate(in);
        state->since=now;
    }
}

static void wheel_obstacle_recenter_targets(unsigned side,float operator_speed,float yaw_rate_error,
    float *left,float *right)
{
    float direction=side==1U ? 1.0f : -1.0f;
    float forward=fminf(operator_speed,100.0f);
    float reverse=fminf(fminf(WHEEL_RECENTER_MAX_REVERSE_DPS,.65f*forward),
        fmaxf(0.0f,2.0f*(direction*yaw_rate_error-8.0f)));
    *left=side==1U ? forward : -reverse;
    *right=side==2U ? forward : -reverse;
}

static float wheel_obstacle_recenter_torque(unsigned side,float pid_torque,float common,float budget,
    float healthy_target,float healthy_speed)
{
    if (healthy_target>=0.0f || healthy_speed<=healthy_target+6.0f) return pid_torque;
    float direction=side==1U ? 1.0f : -1.0f;
    float requested=fmaxf(direction*pid_torque,fmaxf(0.0f,common+24.0f));
    return direction*fminf(budget,requested);
}

#endif
