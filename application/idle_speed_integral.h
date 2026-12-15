#ifndef IDLE_SPEED_INTEGRAL_H
#define IDLE_SPEED_INTEGRAL_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
typedef struct {uint32_t since;bool pending,active;} basic_idle_gate_t;
static bool basic_idle_gate_update(basic_idle_gate_t *s,uint32_t now,bool eligible)
{
    if(!eligible){s->pending=false;s->active=false;return false;}
    if(!s->pending){s->pending=true;s->since=now;}
    s->active=(uint32_t)(now-s->since)>=BASIC_PRO_IDLE_I_SETTLE_MS;return s->active;
}
static float basic_idle_integral_base(float value,float dt,bool driving,bool holding,bool preserving)
{
    /* value为速度误差积分，dt为秒；回中等待静稳时保留已学补偿；原0.35秒泄放仍用于制动或转向等原流程。 */
    if(!driving&&!holding&&!preserving){float f=1.0f-dt/.35f;if(f<0)f=0;if(f>1)f=1;value*=f;}
    if(holding||preserving){float limit=BASIC_PRO_IDLE_I_LIMIT_DEG/BASIC_PRO_LEAN_SPEED_I;if(value>limit)value=limit;if(value<-limit)value=-limit;}
    return value;
}
/* 制动冻结积分，沿用上一段静稳的补偿，排除行驶和起身的瞬态积分。 */
static float basic_brake_integral_base(float integral,float dt,bool driving,bool holding,bool preserving,bool braking,float parked_integral){
    return braking ? parked_integral : basic_idle_integral_base(integral,dt,driving,holding,preserving);
}
static float basic_brake_integral_trial(float base,float filtered_error,float dt,bool freezing,bool braking){
    return base+((freezing||braking)?0.0f:filtered_error*dt);
}
#endif
