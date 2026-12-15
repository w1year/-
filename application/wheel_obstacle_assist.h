#ifndef WHEEL_OBSTACLE_ASSIST_H
#define WHEEL_OBSTACLE_ASSIST_H

#include "wheel_asymmetry_guard.h"

typedef struct {
    uint32_t side, since, last, clear_since;
    bool active, clearing, boost_exhausted;
} wheel_obstacle_t;

typedef struct {
    float left_speed, right_speed;     /* 以驾驶请求方向为正的轮速，度/秒 */
    float left_command, right_command; /* 以驾驶请求方向为正的力矩指令原值 */
    float left_current, right_current; /* 已随行驶方向归一，右电机保留安装负极性 */
    float yaw_rate, heading_error, balance_error; /* 度/秒、度、度 */
    float requested_speed; /* 摇杆给出的平均轮速目标，度/秒 */
} wheel_obstacle_input_t;

#define WHEEL_OBSTACLE_SLOW_DPS 30.0f /* 受阻候选的最高绝对轮速 */
#define WHEEL_OBSTACLE_FAST_DPS 45.0f /* 健侧最低前进轮速 */
#define WHEEL_OBSTACLE_YAW_DPS 8.0f /* IMU 确认偏转的最低有向角速度 */
#define WHEEL_OBSTACLE_ARM_MS 30U /* 轮速差、电流和偏转须持续满足 */
#define WHEEL_OBSTACLE_MAX_MS 300U /* 单轮受阻最多尝试滚过的时间 */
#define WHEEL_OBSTACLE_CLEAR_MS 60U /* 两轮恢复前滚且偏航收敛的确认时间 */
#define WHEEL_OBSTACLE_HEADING_DEG 12.0f /* 等待脱困的最大航向偏差 */
#define WHEEL_OBSTACLE_BALANCE_ERROR_DEG 5.0f /* 继续尝试所允许的最大平衡跟踪误差 */

/* 角误差连续映射为回正偏航目标，大偏差增加纠偏增益。 */
static float wheel_straight_yaw_rate_target(float heading_error)
{
    return -(2.8f+.045f*fabsf(heading_error))*heading_error;
}

static bool wheel_obstacle_low_speed_requested(const wheel_obstacle_input_t *in)
{
    return in->requested_speed>=12.0f && in->requested_speed<60.0f;
}

static unsigned wheel_obstacle_low_speed_side(const wheel_obstacle_input_t *in)
{
    float slow_limit=fmaxf(5.0f,.30f*in->requested_speed);
    float rolling_min=fmaxf(10.0f,.40f*in->requested_speed);
    float gap_min=fmaxf(8.0f,.20f*in->requested_speed);
    if (fabsf(in->left_speed)<=slow_limit && in->right_speed>=rolling_min &&
        in->right_speed-in->left_speed>=gap_min && in->left_command>=55.0f && in->left_current>=45.0f &&
        (in->yaw_rate>=2.5f || in->left_current-fabsf(in->right_current)>=25.0f))
        return 1U;
    if (fabsf(in->right_speed)<=slow_limit && in->left_speed>=rolling_min &&
        in->left_speed-in->right_speed>=gap_min && in->right_command>=55.0f && in->right_current<=-45.0f &&
        (in->yaw_rate<=-2.5f || -in->right_current-fabsf(in->left_current)>=25.0f))
        return 2U;
    return 0U;
}

static unsigned wheel_obstacle_update(wheel_obstacle_t *state, uint32_t now, bool enabled,
                                  const wheel_obstacle_input_t *in)
{
    if (!enabled) {
        *state = (wheel_obstacle_t){0};
        return 0U;
    }
    if (state->side && now - state->last > WHEEL_ASYM_MAX_GAP_MS) {
        if (state->active) state->boost_exhausted = true;
        else *state = (wheel_obstacle_t){0};
    }
    state->last = now;
    bool low_speed=wheel_obstacle_low_speed_requested(in);
    if (!state->active) {
        uint32_t side = 0;
        if (fabsf(in->left_speed) <= WHEEL_OBSTACLE_SLOW_DPS && in->right_speed >= WHEEL_OBSTACLE_FAST_DPS &&
            in->left_command >= WHEEL_ASYM_COMMAND_RAW && fabsf(in->left_current) >= WHEEL_ASYM_CURRENT_RAW &&
            in->right_speed-in->left_speed >= 40.0f &&
            (in->yaw_rate >= WHEEL_OBSTACLE_YAW_DPS || in->right_speed-in->left_speed >= 80.0f))
            side = 1;
        else if (fabsf(in->right_speed) <= WHEEL_OBSTACLE_SLOW_DPS && in->left_speed >= WHEEL_OBSTACLE_FAST_DPS &&
                 in->right_command >= WHEEL_ASYM_COMMAND_RAW && fabsf(in->right_current) >= WHEEL_ASYM_CURRENT_RAW &&
                 in->left_speed-in->right_speed >= 40.0f &&
                 (in->yaw_rate <= -WHEEL_OBSTACLE_YAW_DPS || in->left_speed-in->right_speed >= 80.0f))
            side = 2;
        if (!side && low_speed) side=wheel_obstacle_low_speed_side(in);
        if (!side || side != state->side) {
            state->side = side;
            state->since = now;
            return 0U;
        }
        if (now - state->since < WHEEL_OBSTACLE_ARM_MS) return 0U;
        state->active = true;
    }
    if (now - state->since >= WHEEL_OBSTACLE_MAX_MS ||
        fabsf(in->heading_error) >= WHEEL_OBSTACLE_HEADING_DEG ||
        fabsf(in->balance_error) >= WHEEL_OBSTACLE_BALANCE_ERROR_DEG)
        state->boost_exhausted = true;

    float min_recovery_speed=low_speed ? fmaxf(4.0f,.40f*in->requested_speed) : 18.0f;
    float max_recovery_gap=low_speed ? fminf(20.0f,fmaxf(6.0f,.35f*in->requested_speed)) : 20.0f;
    bool recovered=fminf(in->left_speed,in->right_speed)>min_recovery_speed &&
        fabsf(in->left_speed-in->right_speed)<=max_recovery_gap && fabsf(in->yaw_rate)<6.0f;
    if (recovered && !state->clearing) state->clear_since = now;
    state->clearing = recovered;
    if (recovered && now - state->clear_since >= WHEEL_OBSTACLE_CLEAR_MS) {
        *state = (wheel_obstacle_t){0};
        return 0U;
    }

    /* 额外增扭用完后继续普通直行闭环，直至轮速恢复或杆量回中。 */
    return state->boost_exhausted ? 2U : 1U;
}

/* 给受阻侧叠加沿行驶方向的电流，50ms内升至240原始单位。 */
static float wheel_obstacle_boost(const wheel_obstacle_t *state, unsigned mode, uint32_t now,
                                  const wheel_obstacle_input_t *in, float travel_command,
                                  float pitch_rate, float roll_error)
{
    bool low_speed=wheel_obstacle_low_speed_requested(in);
    float minimum_command=low_speed ? 55.0f : WHEEL_ASYM_COMMAND_RAW;
    float minimum_current=low_speed ? 45.0f : WHEEL_ASYM_CURRENT_RAW;
    if (mode != 1U || state->clearing || travel_command < minimum_command ||
        fabsf(in->balance_error) >= 3.5f || fabsf(pitch_rate) >= 20.0f ||
        fabsf(roll_error) >= 4.0f || fabsf(in->heading_error) >= 10.0f ||
        fabsf(in->yaw_rate) >= 24.0f)
        return 0.0f;
    float speed = state->side == 1U ? in->left_speed : in->right_speed;
    float current = state->side == 1U ? in->left_current : in->right_current;
    if (fabsf(speed) > WHEEL_OBSTACLE_SLOW_DPS ||
        fabsf(current) < minimum_current || fabsf(current) >= 950.0f)
        return 0.0f;
    float fraction = fminf(1.0f, (float)(now-state->since-WHEEL_OBSTACLE_ARM_MS)/50.0f);
    return fminf(240.0f*fraction, fmaxf(0.0f,1100.0f-travel_command));
}

#endif
