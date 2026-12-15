#ifndef DM_STARTUP_BOUNDS_H
#define DM_STARTUP_BOUNDS_H
#include <stdbool.h>
#include <math.h>
typedef struct {float floor[4];bool ready;} dm_startup_bounds_t;
static bool dm_startup_bounds_capture(dm_startup_bounds_t *s,const dm_joint_config_t cfg[4],const float q[4])
{
    s->ready=false;
    for(unsigned i=0;i<4;i++)if(!isfinite(q[i])||q[i]<DM_START_CAPTURE_MIN_RAD||q[i]>cfg[i].maximum)return false;
    for(unsigned i=0;i<4;i++)s->floor[i]=fminf(cfg[i].minimum,q[i]);
    s->ready=true;return true;
}
static float dm_startup_bounds_command_min(const dm_startup_bounds_t *s,const dm_joint_config_t cfg[4],unsigned i)
{
    return s->ready ? s->floor[i] : cfg[i].minimum;
}
#endif
