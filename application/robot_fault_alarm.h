#ifndef ROBOT_FAULT_ALARM_H
#define ROBOT_FAULT_ALARM_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ROBOT_FAULT_NONE=0,
    ROBOT_FAULT_REMOTE=1,
    ROBOT_FAULT_LEG_FEEDBACK,
    ROBOT_FAULT_WHEEL_FEEDBACK,
    ROBOT_FAULT_IMU,
    ROBOT_FAULT_INVALID_STATE,
    ROBOT_FAULT_WHEEL_CAN,
    ROBOT_FAULT_NO_PROGRESS,
    ROBOT_FAULT_STARTUP_TIMEOUT,
    ROBOT_FAULT_LEG_TRACKING,
    ROBOT_FAULT_LEG_CAN
} robot_fault_t;

typedef struct {
    robot_fault_t code;
    uint32_t started_ms;
} robot_fault_beep_t;

/* 同组短鸣150ms，鸣叫之间静音500ms，一组结束后静音3000ms。 */
static inline bool robot_fault_beep_update(robot_fault_beep_t *beep, robot_fault_t code, uint32_t now)
{
    if (beep->code!=code) {
        beep->code=code;
        beep->started_ms=now;
    }
    if (code==ROBOT_FAULT_NONE) return false;
    const uint32_t group_ms=((uint32_t)code-1U)*650U+150U;
    const uint32_t cycle_ms=group_ms+3000U;
    uint32_t elapsed=now-beep->started_ms;
    if (elapsed>=cycle_ms) {
        beep->started_ms+=elapsed/cycle_ms*cycle_ms;
        elapsed%=cycle_ms;
    }
    return elapsed<group_ms && elapsed%650U<150U;
}

#if defined(BASIC_PRO_MODE) && BASIC_PRO_MODE && !BASIC_A2_MODE
extern volatile robot_fault_t robot_fault_code;
extern volatile robot_fault_t robot_last_fault_code;
void robot_fault_raise(robot_fault_t code);
void robot_fault_acknowledge(void);
#endif

#endif
