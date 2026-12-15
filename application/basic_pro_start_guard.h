#ifndef BASIC_PRO_START_GUARD_H
#define BASIC_PRO_START_GUARD_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t left, right;
    float travel_deg;
    uint32_t settle_started;
    float settle_wheel_dps; /* 接管后较快一侧绝对轮速的短时滤波值，度/秒 */
} basic_pro_start_guard_t;

static bool basic_pro_start_travel_exceeded(basic_pro_start_guard_t *guard, uint16_t left, uint16_t right)
{
    /* 9025 单圈编码器；右轮方向相反，先对跨零差值展开，再求净转角。 */
    int32_t left_delta=(int16_t)(left-guard->left);
    int32_t right_delta=(int16_t)(right-guard->right);
    guard->left=left;
    guard->right=right;
    guard->travel_deg+=(float)(left_delta-right_delta)*(180.0f/65536.0f);
    return fabsf(guard->travel_deg)>=BASIC_PRO_START_TRAVEL_LIMIT_DEG;
}

static bool basic_pro_start_pose_settled(float pitch_error,float pitch_rate,float yaw_rate)
{
    return fabsf(pitch_error)<1.5f && fabsf(pitch_rate)<.12f && fabsf(yaw_rate)<10.0f;
}

static bool basic_pro_start_near_stationary(basic_pro_start_guard_t *guard,float max_wheel_dps,
    bool pose_settled,bool rear_settling,float dt)
{
    guard->settle_wheel_dps+=dt/(.16f+dt)*(max_wheel_dps-guard->settle_wheel_dps);
    /* 后倾接管后，两轮实测与滤波均低于45度/秒即可继续收稳。 */
    const float filtered_limit=rear_settling || max_wheel_dps<25.0f ? 45.0f : 36.0f;
    return pose_settled && max_wheel_dps<45.0f && guard->settle_wheel_dps<filtered_limit;
}

static bool basic_pro_rear_settle_trim_ready(const basic_pro_start_guard_t *guard,
    float max_wheel_dps,bool pose_settled)
{
    /* 收速后段，两轮实测低于60度/秒且滤波低于70度/秒时接入小幅零速积分。 */
    return pose_settled && max_wheel_dps<60.0f && guard->settle_wheel_dps<70.0f;
}

static bool basic_pro_start_settle_expired(const basic_pro_start_guard_t *guard,uint32_t now,
    bool stationary,bool near_stationary)
{
    uint32_t elapsed=now-guard->settle_started;
    return !stationary && (elapsed>=BASIC_PRO_START_SETTLE_TIMEOUT_MS+BASIC_PRO_START_SETTLE_GRACE_MS ||
        (elapsed>=BASIC_PRO_START_SETTLE_TIMEOUT_MS && !near_stationary));
}

#endif
