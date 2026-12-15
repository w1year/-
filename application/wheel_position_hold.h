#ifndef WHEEL_POSITION_HOLD_H
#define WHEEL_POSITION_HOLD_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

typedef struct {
    uint16_t left, right;
    float error_deg, request_dps;
    bool anchored, outside_range;
} wheel_position_hold_t;

static float wheel_position_update(wheel_position_hold_t *state, uint16_t left, uint16_t right,
                                   bool manual, bool settled, bool can_correct, float dt)
{
    if (manual) {
        *state = (wheel_position_hold_t){0};
        return 0.0f;
    }
    if (!state->anchored) {
        if (settled) {
            state->left=left;
            state->right=right;
            state->anchored=true;
        }
        return 0.0f;
    }
    /* 编码器为16位单圈读数。差值跨零展开，右轮安装方向与左轮相反。 */
    int32_t dl=(int16_t)(left-state->left), dr=(int16_t)(right-state->right);
    state->left=left;
    state->right=right;
    state->error_deg+=(float)(dl-dr)*(180.0f/65536.0f);
    if (fabsf(state->error_deg)>180.0f) state->outside_range=true;
    if (state->outside_range || !can_correct) {
        state->request_dps=0.0f;
        return 0.0f;
    }
    float beyond=fmaxf(0.0f,fabsf(state->error_deg)-2.0f);
    float desired=-copysignf(fminf(45.0f,1.5f*beyond),state->error_deg);
    float step=75.0f*dt;
    state->request_dps+=fmaxf(-step,fminf(step,desired-state->request_dps));
    return state->request_dps;
}

#endif
