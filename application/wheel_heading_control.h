#ifndef WHEEL_HEADING_CONTROL_H
#define WHEEL_HEADING_CONTROL_H
#include <stdbool.h>
#include <math.h>

/* 车头相对锁定航向的角度误差，转为期望的回正角速度。 */
static float wheel_heading_rate_target(float heading_error, float rate_gain)
{
    return basic_pro_clip(-BASIC_PRO_HEADING_P*heading_error/rate_gain,
        -BASIC_PRO_HEADING_LIMIT/rate_gain,BASIC_PRO_HEADING_LIMIT/rate_gain);
}

/* 停车回正的小积分仅补偿轮胎静摩擦，受共同平衡力矩的剩余预算约束。 */
static float wheel_heading_trim(float *integral, float rate_error, float heading_error,
                                 float proportional, float budget, float dt, bool eligible)
{
    if (!eligible || fabsf(heading_error) < .6f || *integral*heading_error < 0.0f) {
        *integral+=basic_pro_clip(-*integral,-180.0f*dt,180.0f*dt);
        return *integral;
    }
    float trial=basic_pro_clip(*integral+1.6f*rate_error*dt,-60.0f,60.0f);
    float requested=proportional+trial;
    if (fabsf(requested)<=budget || requested*rate_error<0.0f) *integral=trial;
    return *integral;
}

#endif
