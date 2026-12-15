#ifndef WHEEL_OBSTACLE_EARLY_H
#define WHEEL_OBSTACLE_EARLY_H

/* 轮速比、电流和指令共同确认轮胎开始顶住入口，未停转时也可收住健侧。 */
static unsigned wheel_obstacle_early_side(wheel_asymmetry_guard_t *guard, uint32_t now,
                                         bool enabled, const wheel_obstacle_input_t *in)
{
    unsigned side = 0;
    if (enabled && in->left_speed >= -25.0f && in->right_speed >= 70.0f &&
        in->right_speed-in->left_speed >= 45.0f && in->left_speed <= .67f*in->right_speed &&
        in->left_command >= 130.0f && in->left_current >= 120.0f &&
        in->left_current-fabsf(in->right_current) >= 65.0f)
        side=1;
    else if (enabled && in->right_speed >= -25.0f && in->left_speed >= 70.0f &&
             in->left_speed-in->right_speed >= 45.0f && in->right_speed <= .67f*in->left_speed &&
             in->right_command >= 130.0f && in->right_current <= -120.0f &&
             -in->right_current-fabsf(in->left_current) >= 65.0f)
        side=2;

    if (!side || side!=guard->side || now-guard->last>WHEEL_ASYM_MAX_GAP_MS)
        guard->since=now;
    guard->last=now;
    guard->side=side;
    return side && now-guard->since>=30U ? side : 0U;
}

static float wheel_obstacle_early_brake(float requested, float slow_speed, float fast_speed)
{
    float excess=fast_speed-fmaxf(0.0f,slow_speed);
    float limit=fmaxf(-140.0f,1.5f*(65.0f-excess));
    return fminf(requested,limit);
}

#endif
