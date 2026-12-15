#ifndef REAR_CAPTURE_BRAKE_H
#define REAR_CAPTURE_BRAKE_H
#include <math.h>
#include <stdbool.h>
#define REAR_CAPTURE_BOOST_OFF_DPS 80.0f /* 后退绝对轮速低于此值不再增强收速，度/秒 */
#define REAR_CAPTURE_BOOST_FULL_DPS 180.0f /* 后退达到此速度使用全部增强，度/秒 */
static float rear_capture_fast_p(float speed,bool rear_capture,float normal,float boosted){
    if(!rear_capture||!isfinite(speed)||speed>=-REAR_CAPTURE_BOOST_OFF_DPS)return normal;
    float weight=(-speed-REAR_CAPTURE_BOOST_OFF_DPS)/(REAR_CAPTURE_BOOST_FULL_DPS-REAR_CAPTURE_BOOST_OFF_DPS);
    if(weight>1)weight=1;
    return normal+(boosted-normal)*weight;
}
#endif
