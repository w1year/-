#ifndef WHEEL_OBSTACLE_RETRY_H
#define WHEEL_OBSTACLE_RETRY_H

enum { RETRY_IDLE, RETRY_STOP, RETRY_RETREAT, RETRY_ALIGN, RETRY_FORWARD, RETRY_HOLD, RETRY_COMPLETE };

typedef struct {
    unsigned phase;
    uint32_t phase_since, settle_since;
    bool settling;
    float left_travel, right_travel;
    unsigned hold_reason;
    uint32_t pause_since;
    bool paused;
} wheel_retry_t;

/* 健侧因航向纠偏开始反转时，仍可识别另一侧在顶着入口。
 * 只授权减速退开，保留对受阻轮额外增扭的原判断。 */
static bool wheel_retry_opposite_update(wheel_asymmetry_guard_t *guard, uint32_t now,
                                        bool enabled, const wheel_obstacle_input_t *in)
{
    unsigned side = 0;
    if (enabled && fabsf(in->left_speed) <= 15.0f && in->right_speed <= -50.0f &&
        in->left_command >= 130.0f && in->left_current >= 110.0f)
        side = 1;
    else if (enabled && fabsf(in->right_speed) <= 15.0f && in->left_speed <= -50.0f &&
             in->right_command >= 130.0f && in->right_current <= -110.0f)
        side = 2;
    if (side == 0U || side != guard->side || now-guard->last > WHEEL_ASYM_MAX_GAP_MS)
        guard->since = now;
    guard->last = now;
    guard->side = side;
    return side != 0U && now-guard->since >= 80U;
}

static void wheel_retry_phase(wheel_retry_t *state, unsigned phase, uint32_t now)
{
    *state = (wheel_retry_t){phase, now, 0, false, 0, 0, 0, 0, false};
}

static float wheel_retry_backing_sync(const wheel_obstacle_input_t *in)
{
    /* 左轮退得更快时，增左减右；只叠加有限的小幅差动电流。 */
    float correction = 1.8f * (in->right_speed-in->left_speed);
    return fmaxf(-45.0f,fminf(45.0f,correction));
}

static void wheel_retry_hold(wheel_retry_t *state, uint32_t now, unsigned reason)
{
    wheel_retry_phase(state,RETRY_HOLD,now);
    state->hold_reason=reason;
}

static float wheel_retry_speed(wheel_retry_t *state, uint32_t now, float dt,
                               bool enabled, bool neutral_pause, unsigned obstacle_mode, bool retry_needed,
                               const wheel_obstacle_input_t *in, float pitch_rate,
                               float roll_error, float normal_target)
{
    /* 只有已经退开的阶段允许回中暂停。回中期间不请求移动；
     * 再次前推才恢复对准。转向、倒车或升降取消这次尝试。 */
    if (neutral_pause && state->phase == RETRY_ALIGN) {
        if (!state->paused) {
            state->pause_since=now;
            state->paused=true;
            state->settling=false;
        }
        if (now-state->pause_since < 3000U) return 0.0f;
    }
    if (!enabled) {
        wheel_retry_phase(state, RETRY_IDLE, now);
        return normal_target;
    }
    if (state->paused) {
        if (now-state->pause_since >= 3000U) {
            wheel_retry_phase(state, RETRY_IDLE, now);
            return normal_target;
        }
        state->phase_since=now;
        state->paused=false;
    }
    if (state->phase == RETRY_IDLE) {
        if (!retry_needed) return normal_target;
        wheel_retry_phase(state, RETRY_STOP, now);
    }
    if (state->phase == RETRY_COMPLETE) return normal_target;
    if (state->phase == RETRY_HOLD) return 0.0f;
    unsigned attitude_mask = (fabsf(in->balance_error) >= 4.5f ? 1U : 0U) |
        (fabsf(pitch_rate) >= 25.0f ? 2U : 0U) | (fabsf(roll_error) >= 4.0f ? 4U : 0U) |
        (fabsf(in->heading_error) >= 18.0f ? 8U : 0U) | (fabsf(in->yaw_rate) >= 45.0f ? 16U : 0U);
    if (attitude_mask) {
        wheel_retry_hold(state,now,attitude_mask);
        return 0.0f;
    }

    uint32_t elapsed = now-state->phase_since;
    float max_speed = fmaxf(fabsf(in->left_speed),fabsf(in->right_speed));
    bool pitch_stable = fabsf(pitch_rate) < 8.0f;

    switch (state->phase) {
    case RETRY_STOP:
    case RETRY_ALIGN: {
        bool braking = state->phase == RETRY_STOP;
        if (braking) {
            state->left_travel -= in->left_speed * dt;
            state->right_travel -= in->right_speed * dt;
        }
        bool both_backing = in->left_speed <= -2.0f && in->right_speed <= -2.0f &&
                            max_speed <= 65.0f && fabsf(in->left_speed-in->right_speed) <= 25.0f;
        /* 制动中的同向后滚可接入受控后退；对准阶段仍要求车速足够低。 */
        bool ready = pitch_stable && fabsf(in->yaw_rate) < 7.0f &&
                     (braking ? (max_speed < 20.0f || both_backing) :
                                (max_speed < 30.0f && fabsf(in->heading_error) < 3.0f));
        if (ready && !state->settling) state->settle_since=now;
        state->settling=ready;
        if (ready && now-state->settle_since >= 70U) {
            bool backed_away = fminf(state->left_travel,state->right_travel) >= 10.0f;
            unsigned next = !braking ? RETRY_FORWARD : (backed_away ? RETRY_ALIGN : RETRY_RETREAT);
            float left = state->left_travel, right = state->right_travel;
            wheel_retry_phase(state,next,now);
            if (next == RETRY_RETREAT) {
                state->left_travel = left;
                state->right_travel = right;
            }
        } else if (elapsed >= (braking ? 1800U : 1200U)) {
            wheel_retry_hold(state,now,braking ? 32U : 64U);
        }
        return 0.0f;
    }
    case RETRY_RETREAT:
        state->left_travel -= in->left_speed*dt;
        state->right_travel -= in->right_speed*dt;
        if (fminf(state->left_travel,state->right_travel) >= 10.0f ||
            fmaxf(state->left_travel,state->right_travel) >= 24.0f || elapsed >= 1100U) {
            bool backed_away = fminf(state->left_travel,state->right_travel) >= 7.0f;
            if (backed_away) wheel_retry_phase(state,RETRY_ALIGN,now);
            else wheel_retry_hold(state,now,128U);
            return 0.0f;
        }
        return -45.0f;
    case RETRY_FORWARD:
        if (obstacle_mode != 0U || elapsed >= 1500U) {
            wheel_retry_hold(state,now,obstacle_mode != 0U ? 256U : 512U);
            return 0.0f;
        }
        state->left_travel += in->left_speed*dt;
        state->right_travel += in->right_speed*dt;
        if (fminf(state->left_travel,state->right_travel) >= 42.0f)
            wheel_retry_phase(state, RETRY_COMPLETE, now);
        return fminf(normal_target,60.0f);
    default:
        return 0.0f;
    }
}

#endif
