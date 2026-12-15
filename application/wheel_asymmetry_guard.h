#ifndef WHEEL_ASYMMETRY_GUARD_H
#define WHEEL_ASYMMETRY_GUARD_H
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#define WHEEL_ASYM_SLOW_DPS 10.0f /* 疑似受阻轮最高绝对速度，度/秒 */
#define WHEEL_ASYM_FAST_DPS 80.0f /* 另一轮最低绝对速度，度/秒 */
#define WHEEL_ASYM_COMMAND_RAW 100.0f /* 静止侧最低指令绝对值，协议原始值，不是安培 */
#define WHEEL_ASYM_CURRENT_RAW 80.0f /* 静止侧最低反馈电流绝对值，协议原始值 */
#define WHEEL_ASYM_CONFIRM_MS 250U /* 多条件连续满足250ms触发，不识别为已确认机械堵转 */
#define WHEEL_ASYM_MAX_GAP_MS 50U /* 采样间隔超过50ms重新计时，不能把缺采时间算作连续异常 */
typedef struct{bool pending,seen;uint32_t since,last,side,duration;}wheel_asymmetry_guard_t;
static bool wheel_asymmetry_update(wheel_asymmetry_guard_t *g,uint32_t now,float ls,float rs,float lc,float rc,float li,float ri,bool enabled){
    uint32_t side=0;
    if(enabled&&isfinite(ls)&&isfinite(rs)&&isfinite(lc)&&isfinite(rc)&&isfinite(li)&&isfinite(ri)){
        if(fabsf(ls)<=WHEEL_ASYM_SLOW_DPS&&fabsf(rs)>=WHEEL_ASYM_FAST_DPS&&fabsf(lc)>=WHEEL_ASYM_COMMAND_RAW&&fabsf(li)>=WHEEL_ASYM_CURRENT_RAW)side=1;
        else if(fabsf(rs)<=WHEEL_ASYM_SLOW_DPS&&fabsf(ls)>=WHEEL_ASYM_FAST_DPS&&fabsf(rc)>=WHEEL_ASYM_COMMAND_RAW&&fabsf(ri)>=WHEEL_ASYM_CURRENT_RAW)side=2;
    }
    bool gap=g->seen&&(uint32_t)(now-g->last)>WHEEL_ASYM_MAX_GAP_MS;
    g->last=now;g->seen=true;
    if(!side){g->pending=false;g->side=0;g->duration=0;return false;}
    if(!g->pending||side!=g->side||gap){g->since=now;g->pending=true;g->side=side;}
    g->duration=(uint32_t)(now-g->since);
    return g->duration>=WHEEL_ASYM_CONFIRM_MS;
}
#endif
