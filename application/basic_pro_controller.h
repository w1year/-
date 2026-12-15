#ifndef BASIC_PRO_CONTROLLER_H
#define BASIC_PRO_CONTROLLER_H
#include "idle_speed_integral.h"
#include "wheel_position_hold.h"
#include "rear_capture_brake.h"
#include "wheel_asymmetry_guard.h"
#include "wheel_obstacle_assist.h"
#include "wheel_straight_control.h"
#include "basic_pro_start_guard.h"
#include <stdlib.h>
/* Included once by chassis_task.c. All commands go through the shared CAN sender.
 * pro P/D units: raw torque per degree, raw torque per negative rad/s derivative.
 * Velocity integrator is float but retains pro's 1.4 per 10 ms scaling.
 */
extern volatile uint8_t INS_calibration_state, basic_pro_leg_stop_request;
extern volatile uint32_t INS_sample_count, INS_sample_tick, leg_bench_not_ready_mask;
extern volatile uint8_t wheel_diag_raw[2][7][8];
volatile uint8_t basic_pro_state; /* 0 stopped, 1 waiting, 2 active, 3 fault */ /* 平衡状态：0停止、1等待就绪、2运行、3故障锁定 */
volatile uint32_t basic_pro_stop_reason, basic_pro_stop_tick, basic_pro_wait_mask; /* 停止原因码、停止时刻ms、等待条件位图；原因码见停止调用处 */
volatile uint32_t basic_pro_run_started, basic_pro_run_count, basic_pro_leg_exit_mask; /* 本轮启动时刻ms、累计启动次数、退出时腿部未就绪位图 */
volatile float basic_pro_diag[16],basic_pro_stop_diag[16]; /* 运行及停止快照：0俯仰角/1中立角/2角误差/3俯仰速度；4轮速/5目标轮速；6速度等效输出/7转向/8左轮/9右轮；10横滚/11平衡输出/12速度误差滤波/13旧积分等效量/14偏航速度/15微调 */
volatile uint8_t basic_pro_stop_status[2][8]; /* 停止时左右轮原始状态帧，各8字节 */
volatile float basic_pro_cascade_diag[6]; /* lean deg, target deg, attitude error, I deg, requested lean, common raw */ /* 串级诊断：目标倾角补偿、目标角、角误差、积分倾角、未限幅倾角、共同力矩；角为度，力矩为原始值 */
#if BASIC_LEG_HEIGHT_CONTROL
extern volatile float dm_leg_height_motion_diag[4];
#endif
static basic_idle_gate_t basic_pro_idle_gate, basic_pro_parked_gate;
static wheel_position_hold_t basic_pro_position_hold;
volatile float wheel_position_hold_diag[4]; /* 已记位、纵向误差轮角、回位轮速、超范围锁定 */
static float basic_pro_parked_integral; /* 最近一次静稳停车学到的平衡积分，度 */
volatile uint32_t basic_pro_idle_integral_mode; /* 0原流程，1回中冻结已学补偿，2静稳后继续积分学习 */
volatile float basic_pro_idle_hold_diag[4]; /* 积分保持启用、静稳计时ms、速度积分倾角度、当前积分倾角限幅度 */
volatile float basic_pro_neutral_deg=BASIC_PRO_NEUTRAL_DEG; /* 可读取和调试的中立俯仰角，度，初值来自配置 */
volatile float basic_pro_drive_monitor[2]; /* window ms, signed progress degrees */ /* 运动监测：窗口时长ms、沿指令方向累计轮转角度 */
static bool basic_pro_progress_active;
static uint32_t basic_pro_progress_tick; /* 运动进展检测窗口开始时间，ms */
static float basic_pro_progress, basic_pro_progress_direction; /* 沿目标方向累计轮转角，度；目标方向为正负1 */
volatile float basic_pro_turn_i; /* 转向积分输出，A1力矩原始值 */
volatile uint32_t basic_pro_control_ready; /* 起身后是否完成回中静稳确认，1才开放行驶、转向和调腿 */
static uint32_t basic_pro_control_settle_tick; /* 起身后静稳确认起始时刻，ms */
static bool basic_pro_control_settling;
static basic_pro_start_guard_t basic_pro_start_guard;
volatile float basic_pro_start_settle_diag[5]; /* 接管后耗时ms、轮速滤波、接近静稳、严格静稳、零速积分启用 */
volatile uint32_t basic_pro_start_phase; /* 0 normal entry, 1 righting, 2 completed, 3 aborted */ /* 起身阶段：0正常直接进入、1自动起身、2起身完成、3起身中止 */
volatile float basic_pro_start_diag[6]; /* initial error, error, torque, elapsed ms, speed, pitch dps */ /* 起身诊断：初始角误差度、当前角误差度、力矩原始值、经过ms、轮速度/秒、俯仰速度/秒 */
static uint32_t basic_pro_start_tick,basic_pro_start_settle_tick; /* 起身开始及捕获稳定起始时刻，ms */
static bool basic_pro_start_settling,basic_pro_start_front; /* 是否正在捕获稳定；是否从前倾姿态起身 */
static float basic_pro_start_initial_error,basic_pro_start_best_error,basic_pro_start_output; /* 初始及最佳绝对角误差度；当前起身共同力矩原始值 */
volatile float basic_pro_heading_diag[6]; /* yaw deg, reference deg, error deg, request dps, heading raw, rate raw */ /* 航向诊断：实际角/参考角/误差角均为度；目标偏航速度为度/秒；最后两项为原始力矩 */
static float basic_pro_heading_integral; /* 自动回正积分，与手动转向积分独立 */
volatile float wheel_heading_cascade_diag[4]; /* 自动回正目标角速度、速度误差、自动积分、可用差动力矩 */
volatile float wheel_straight_diag[5]; /* 杆量目标、实际平均轮速、运行目标、轻扰动保速状态、横向误差等效轮角 */
static bool basic_pro_straight_active;
static float basic_pro_straight_lateral;
static wheel_straight_speed_pid_t basic_pro_straight_speed;
volatile float wheel_heading_pursuit_diag[4]; /* 峰值航向误差、最大单侧差速目标、当前平均目标、反向目标出现次数 */
static bool basic_pro_heading_reversing;
volatile float wheel_heading_peak_sample[10]; /* 时刻、偏差、偏航速度、平均目标、左右目标、左右实测、左右力矩 */
volatile float wheel_standstill_mix_diag[10]; /* 最大调整时刻、前进杆、平均目标、左右速度、航向误差、偏航速度、共同力矩、调整前后差动 */
volatile float wheel_heading_peak_control[8]; /* 水平俯仰、平衡误差、俯仰速度、横滚误差、共同力矩、差动余量、制动请求、反转使能 */
volatile float wheel_fast_brake_diag[4]; /* 当前请求原值、峰值请求绝对值、触发时最大快侧轮速、启用周期数 */
volatile float wheel_straight_pid_diag[8]; /* 左右轮速目标、左右实测轮速、差动力矩、越障尝试、差速误差、积分 */
static float basic_pro_heading_reference; /* 航向保持参考角，rad */
static bool basic_pro_armed; /* 是否经过停止端档重新准备启动 */
static uint32_t basic_pro_last_tick; /* 上周期及连续超速开始时刻，ms */
static bool basic_pro_drive_input; /* 是否开始超速计时；上周期有无前后行驶输入 */
static float basic_pro_speed_filter, basic_pro_speed_integral, basic_pro_yaw_integral; /* 轮速误差滤波值度/秒；轮速误差时间积分量度；转向积分力矩原始值 */
static float basic_pro_target_speed, basic_pro_trim, basic_pro_speed_output; /* 平滑轮速目标度/秒、中立角微调度、速度外环输出倾角度 */
static float basic_pro_last_drive_direction; /* 上次非零行驶方向，正负1 */
static bool basic_pro_braking;
volatile float basic_pro_level_motion[3]; /* 制动状态、未限速轮速请求、轮控动态倾角 */
static bool basic_pro_rear_capture_braking; /* 仅后倾起身交接后的短时收速；手动操纵或制动结束立即退出 */
static uint32_t basic_pro_brake_tick,basic_pro_brake_settle_tick; /* 松杆制动开始及低速稳定开始时刻，ms */
static bool basic_pro_brake_settling;
static float basic_pro_clip(float v,float lo,float hi){return v<lo ? lo : (v>hi ? hi : v);}
#include "wheel_heading_control.h"
static float basic_pro_rc(int v){return (v>10 || v<-10) ? (float)v : 0.0f;} /* v为遥控原始量；前后及微调死区为正负10 */
static wheel_obstacle_t basic_pro_obstacle;
volatile float wheel_obstacle_boost_diag[2]; /* 受阻轮侧、附加电流指令原始值 */
volatile float wheel_obstacle_diag[4]; /* 受阻侧(1左2右)、阶段(0普通1低速2零速)、原杆量目标、两轮共同速度目标 */
static void basic_pro_reset_integrators(void)
{
    basic_pro_idle_gate.pending=false;basic_pro_idle_gate.active=false;basic_pro_idle_integral_mode=0;
    basic_pro_parked_gate = (basic_idle_gate_t){0};
    basic_pro_parked_integral = 0.0f;
    basic_pro_position_hold = (wheel_position_hold_t){0};
    basic_pro_heading_integral=0.0f;
    basic_pro_straight_active=false;
    basic_pro_straight_lateral=0.0f;
    basic_pro_straight_speed=(wheel_straight_speed_pid_t){0};
    basic_pro_heading_reversing=false;
    for (unsigned i=0;i<5U;i++) wheel_straight_diag[i]=0.0f;
    for (unsigned i=0;i<8U;i++) wheel_straight_pid_diag[i]=0.0f;
    basic_pro_obstacle = (wheel_obstacle_t){0};
    basic_pro_progress_active=false;
    basic_pro_speed_filter=basic_pro_speed_integral=basic_pro_yaw_integral=0;
    basic_pro_target_speed=0;basic_pro_speed_output=0;basic_pro_last_drive_direction=0;basic_pro_braking=false;basic_pro_rear_capture_braking=false;basic_pro_brake_settling=false;basic_pro_drive_input=false;
}
static void basic_pro_close(void)
{
    send_9025motor_off_command(1);send_9025motor_off_command(3);
}
static void basic_pro_stop(robot_fault_t reason)
{
    robot_fault_raise(reason);
    basic_pro_stop_reason=robot_fault_code;basic_pro_stop_tick=HAL_GetTick();
    if(basic_pro_start_phase==1U || reason==ROBOT_FAULT_STARTUP_TIMEOUT)
        basic_pro_start_phase=3U;
    basic_pro_leg_exit_mask=leg_bench_not_ready_mask;
    for(unsigned j=0;j<16;j++)basic_pro_stop_diag[j]=basic_pro_diag[j];
    for(unsigned i=0;i<2;i++)for(unsigned j=0;j<8;j++)basic_pro_stop_status[i][j]=wheel_diag_raw[i][1][j];
    basic_pro_leg_stop_request=1;basic_pro_armed=false;basic_pro_control_ready=0;basic_pro_control_settling=false;
    basic_pro_state=robot_fault_code==ROBOT_FAULT_NONE ? 0U : 3U;
    basic_pro_close();wheel_basic_trace_freeze();basic_pro_reset_integrators();
}
/* One 10 ms task iteration. No busy wait and no fixed-duration/one-shot exit. */
static void basic_pro_tick(chassis_move_t *move)
{
    uint32_t now=HAL_GetTick();
#if DM_LEG_TEACH_ONLY
    /* Dedicated leg-only image: no wheel enable or torque command can be reached. */
    static uint32_t leg_only_off_tick;
    (void)move;
    basic_pro_state=0;basic_pro_leg_stop_request=0;
    if(!leg_only_off_tick || (uint32_t)(now-leg_only_off_tick)>=250U){basic_pro_close();leg_only_off_tick=now;}
    wheel_feedback_monitor_tick();return;
#endif
    const RC_ctrl_t *rc=move->chassis_RC;
    bool online=remote_control_is_online()!=0;
    bool stop_selected=online && rc->rc.s[1]==1U;
    static bool previous_stop_selected;
    bool acknowledge=stop_selected && !previous_stop_selected;
    previous_stop_selected=stop_selected;
    if(stop_selected){
        if(basic_pro_state==2U)basic_pro_stop(ROBOT_FAULT_NONE);
        if(acknowledge)robot_fault_acknowledge();
        basic_pro_leg_stop_request=0;basic_pro_armed=true;basic_pro_state=0;
        basic_pro_reset_integrators();basic_pro_last_tick=now;
        wheel_feedback_monitor_tick();return;
    }
    if(!online || rc->rc.s[1]!=3U){
        if(basic_pro_state==2U)basic_pro_stop(online ? ROBOT_FAULT_NONE : ROBOT_FAULT_REMOTE);
        basic_pro_armed=false;basic_pro_last_tick=now;
        wheel_feedback_monitor_tick();return;
    }
    if(basic_pro_state==3U || !basic_pro_armed){wheel_feedback_monitor_tick();return;}
    uint32_t wait=0;
    if(INS_calibration_state!=2U || !INS_sample_count || (uint32_t)(now-INS_sample_tick)>50U)wait|=1U; /* IMU成功校准状态为2，且至少有一帧；数据超过50ms未更新则等待或停止 */
    if(!leg_wheel_bench_ready())wait|=2U;
    if(!wheel_control_feedback_ready())wait|=4U;
    float angle=(*move->carangle-BODY_LEVEL_PITCH_ZERO_RAD)*57.295779513f; /* 车体俯仰角，rad乘57.295779513转换为度 */
    float pitch_rate=move->chassis_gyro_data[1]; /* 俯仰角速度，rad/s；平衡D项直接使用此单位 */
    float yaw_rate=move->chassis_gyro_data[2]*57.295779513f; /* 车体偏航角速度，度/秒 */
    float yaw_angle=move->chassis_INS_angle[0]; /* 车体偏航角，rad */
    float roll=move->chassis_INS_angle[2]*57.295779513f; /* 车体横滚角，度 */
    if(!isfinite(angle)||!isfinite(pitch_rate)||!isfinite(yaw_rate)||!isfinite(roll)||!isfinite(yaw_angle))wait|=8U;
    float trim_target=basic_pro_clip(basic_pro_rc(rc->rc.ch[4])/660.0f,-1,1)*BASIC_PRO_MAX_TRIM_DEG; /* 通道4映射到正负MAX_TRIM_DEG；660为遥控满量程 */
    uint32_t elapsed=now-basic_pro_last_tick;
    float dt=(elapsed>0U && elapsed<=50U) ? elapsed*.001f : .01f; /* 实际周期换算秒；有效间隔1至50ms，异常时使用0.01秒 */
    basic_pro_trim+=basic_pro_clip(trim_target-basic_pro_trim,-dt,dt); /* 1 degree/s */ /* 微调角以1度/秒变化，避免中立点跳变 */
    float arming_neutral=basic_pro_neutral_deg+basic_pro_trim;
#if BASIC_LEG_HEIGHT_CONTROL
    /* 起身与正常平衡共用本次腿姿对应的水平目标。 */
    float neutral=get_leg_balance_level_neutral_rad()*57.295779513f+basic_pro_trim;
#else
    float neutral=arming_neutral;
#endif
    if(!isfinite(neutral)||!isfinite(arming_neutral))wait|=8U;
    basic_pro_wait_mask=wait;
    basic_pro_diag[0]=angle;basic_pro_diag[1]=neutral;basic_pro_diag[2]=angle-neutral;
    basic_pro_diag[3]=pitch_rate*57.295779513f;basic_pro_diag[10]=roll;
    if(wait){
        if(basic_pro_state==2U){
            robot_fault_t reason=(wait&1U) ? ROBOT_FAULT_IMU :
                ((wait&8U) ? ROBOT_FAULT_INVALID_STATE :
                ((wait&2U) ? ROBOT_FAULT_LEG_FEEDBACK : ROBOT_FAULT_WHEEL_FEEDBACK));
            basic_pro_stop(reason);
        }else {
            basic_pro_state=1;
            if (INS_calibration_state==3U) robot_fault_raise(ROBOT_FAULT_IMU);
            wheel_feedback_monitor_tick();
        }
        basic_pro_last_tick=now;return;
    }
    int left_speed=move->motomeasure1->speed_rpm,right_speed=move->motomeasure2->speed_rpm; /* 左右轮反馈字段虽然名为speed_rpm，9025本协议实际单位为度/秒 */
    if(basic_pro_state!=2U){
        /* Do not arm into a pre-spinning wheel or a moving chassis. */
        if(left_speed>30||left_speed<-30||right_speed>30||right_speed<-30||fabsf(pitch_rate)>.15f){ /* 起动前两轮必须均不超过30度/秒且俯仰速度不超过0.15rad/s */
            basic_pro_state=1;basic_pro_wait_mask|=32U;wheel_feedback_monitor_tick();return;
        }
        if(fabsf(angle-neutral)>3.0f){ /* 俯仰偏差超过3度才进入自动起身准备检查 */
            if(fabsf(angle-arming_neutral)>BASIC_PRO_START_TILT_DEG || fabsf(roll)>BASIC_PRO_START_ROLL_DEG){
                basic_pro_state=1;basic_pro_wait_mask|=128U;wheel_feedback_monitor_tick();return;
            }
            if(fabsf((float)rc->rc.ch[0])>30 || fabsf((float)rc->rc.ch[1])>30 || fabsf((float)rc->rc.ch[4])>30){ /* 倾斜起身前转向、前后、微调通道各须回到正负30内 */
                basic_pro_state=1;basic_pro_wait_mask|=64U;wheel_feedback_monitor_tick();return;
            }
        }
        for (unsigned i=0;i<4U;++i) {
            wheel_heading_pursuit_diag[i]=0.0f;
            wheel_fast_brake_diag[i]=0.0f;
        }
        for (unsigned i=0;i<10U;++i) {
            wheel_heading_peak_sample[i]=0.0f;
            wheel_standstill_mix_diag[i]=0.0f;
        }
        for (unsigned i=0;i<8U;++i) wheel_heading_peak_control[i]=0.0f;
        wheel_basic_trace_begin();
        bool a=send_9025torque_control_command(1,0),b=send_9025torque_control_command(3,0); /* 左轮电机ID1、右轮ID3；先发零力矩再使能，避免残留命令 */
        if(a && b){a=send_9025motor_enable_command(1);b=send_9025motor_enable_command(3);}
        if(!a || !b){basic_pro_stop(ROBOT_FAULT_WHEEL_CAN);return;}
        basic_pro_reset_integrators();basic_pro_last_tick=now;
        basic_pro_heading_reference=yaw_angle;
        basic_pro_run_started=now;basic_pro_run_count++;basic_pro_state=2;basic_pro_stop_reason=0;
        basic_pro_start_phase=fabsf(angle-neutral)>3.0f ? 1U : 0U; /* 俯仰误差大于3度走自动起身，否则直接进入正常平衡 */
        /* 已水平静止可立即进入；低角度但还在偏斜或滚动时先收稳。 */
        basic_pro_control_ready=basic_pro_start_phase==0U && fabsf(angle-neutral)<1.0f &&
            fabsf(pitch_rate)<.12f && abs(left_speed)<15 && abs(right_speed)<15 && fabsf(yaw_rate)<15.0f;
        basic_pro_control_settling=false;
        basic_pro_start_guard=(basic_pro_start_guard_t){
            move->motomeasure1->ecd,move->motomeasure2->ecd,0.0f,now,(float)fmaxf(abs(left_speed),abs(right_speed))
        };
        for (unsigned i=0;i<5U;++i) basic_pro_start_settle_diag[i]=0.0f;
        basic_pro_start_tick=now;basic_pro_start_settling=false;basic_pro_start_front=angle<neutral;
        basic_pro_start_initial_error=basic_pro_start_best_error=fabsf(angle-neutral);
        basic_pro_start_output=0;
        for(unsigned j=0;j<6;j++)basic_pro_start_diag[j]=0;
    
    }
    if (!basic_pro_control_ready && basic_pro_start_travel_exceeded(&basic_pro_start_guard,
            move->motomeasure1->ecd,move->motomeasure2->ecd)) {
        basic_pro_stop(ROBOT_FAULT_STARTUP_TIMEOUT);return;
    }
    if(basic_pro_start_phase==1U){
        float error=angle-neutral,abs_error=fabsf(error);
        float speed=((float)left_speed-(float)right_speed)*.5f; /* 统一前进方向的平均轮速，度/秒；右轮原始前进速度为负 */
        uint32_t start_elapsed=now-basic_pro_start_tick;
        if(abs_error<basic_pro_start_best_error)basic_pro_start_best_error=abs_error;
        basic_pro_start_diag[0]=basic_pro_start_initial_error;basic_pro_start_diag[1]=error;
        basic_pro_start_diag[3]=(float)start_elapsed;basic_pro_start_diag[4]=speed;
        basic_pro_start_diag[5]=pitch_rate*57.295779513f;
        if(start_elapsed>=BASIC_PRO_START_TIMEOUT_MS ||
           (start_elapsed>=1500U && basic_pro_start_best_error>basic_pro_start_initial_error-1.0f)){ /* 起身1.5秒后若最佳角误差未改善至少1度，则判定起身无进展 */
            basic_pro_stop(ROBOT_FAULT_STARTUP_TIMEOUT);return;
        }
        /* Front startup should not coast near upright waiting for speed to fall
         * without a velocity loop. Hand over earlier, retaining matched torque. */
        float capture_angle=basic_pro_start_front?4.0f:8.0f; /* 起身转正常平衡的角误差捕获门限，度 */
        float capture_rate=basic_pro_start_front?.35f:.65f; /* 起身转正常平衡的俯仰角速度门限，rad/s */
        float capture_speed=basic_pro_start_front ? 220.0f : 360.0f; /* 起身捕获平均轮速门限，前倾220、后倾360度/秒 */
        if(abs_error<capture_angle && fabsf(pitch_rate)<capture_rate && fabsf(speed)<capture_speed){
            if(!basic_pro_start_settling){basic_pro_start_settling=true;basic_pro_start_settle_tick=now;}
        }else basic_pro_start_settling=false;
        if(basic_pro_start_settling && (uint32_t)(now-basic_pro_start_settle_tick)>=(basic_pro_start_front?100U:40U)){ /* 前倾保持原100ms；后倾在8度、0.65rad/s、360度/秒内连续40ms交给正常平衡，保留力矩匹配与后续回中静稳门限 */
            /* Match common torque across startup/normal controllers despite different P/D. */
            float handoff_lean=error-(basic_pro_start_output+BASIC_PRO_BALANCE_D*pitch_rate)/BASIC_PRO_BALANCE_P; /* 计算切换倾角，匹配起身与正常控制器力矩，减少突变，单位度 */
            basic_pro_start_phase=2U;basic_pro_reset_integrators();
            basic_pro_start_guard.settle_started=now;
            basic_pro_start_guard.settle_wheel_dps=fmaxf(abs(left_speed),abs(right_speed));
            basic_pro_speed_output=basic_pro_clip(handoff_lean,BASIC_PRO_MIN_LEAN_DEG,BASIC_PRO_MAX_LEAN_DEG);
            basic_pro_speed_filter=speed;
            basic_pro_braking=true;basic_pro_brake_tick=now;basic_pro_brake_settling=false;
            basic_pro_rear_capture_braking=!basic_pro_start_front;
            basic_pro_heading_reference=yaw_angle;
            basic_pro_last_tick=now;
        }else{
            float start_p=basic_pro_start_front ? BASIC_PRO_FRONT_START_P : BASIC_PRO_START_P;
            float start_d=basic_pro_start_front ? BASIC_PRO_FRONT_START_D : BASIC_PRO_START_D;
            float requested_start=basic_pro_clip(start_p*error-start_d*pitch_rate,
                -BASIC_PRO_START_TORQUE_LIMIT,BASIC_PRO_START_TORQUE_LIMIT);
            /* Ramp the available budget, but never delay PD braking or a sign change. */
            float available=basic_pro_clip(BASIC_PRO_START_TORQUE_SLEW*(float)start_elapsed*.001f,0,BASIC_PRO_START_TORQUE_LIMIT); /* 起身可用力矩预算按时间增加，ms乘0.001换秒 */
            basic_pro_start_output=basic_pro_clip(requested_start,-available,available);
            float start_yaw=basic_pro_start_front ? basic_pro_clip(BASIC_PRO_FRONT_START_YAW_P*yaw_rate,
                -BASIC_PRO_FRONT_START_YAW_LIMIT,BASIC_PRO_FRONT_START_YAW_LIMIT) : 0.0f;
            float common_budget=BASIC_PRO_START_TORQUE_LIMIT-fabsf(start_yaw); /* 总单轮预算扣除转向分量后，剩余共同平衡力矩预算 */
            basic_pro_start_output=basic_pro_clip(basic_pro_start_output,-common_budget,common_budget);
            int16_t left=(int16_t)(basic_pro_start_output+start_yaw),right=(int16_t)(-basic_pro_start_output+start_yaw);
            basic_pro_start_diag[2]=basic_pro_start_output;
            basic_pro_diag[4]=speed;basic_pro_diag[5]=0;basic_pro_diag[6]=0;basic_pro_diag[7]=start_yaw;
            basic_pro_diag[8]=left;basic_pro_diag[9]=right;
            basic_pro_diag[11]=requested_start;basic_pro_diag[12]=0;basic_pro_diag[13]=0; /* 0.03仅用于旧积分等效诊断换算，不是当前速度积分增益 */
            basic_pro_diag[14]=yaw_rate;basic_pro_diag[15]=basic_pro_trim;
            move->givecurrent1=left;move->givecurrent2=-right;
            bool a=send_9025torque_control_command(1,left),b=send_9025torque_control_command(3,right);
            if(!a || !b){basic_pro_stop(ROBOT_FAULT_WHEEL_CAN);return;}
            basic_pro_last_tick=now;wheel_basic_status_poll();return;
        }
    }
#if !BASIC_LEG_HEIGHT_CONTROL
    neutral+=BASIC_PRO_BALANCE_TRIM_DEG;
#endif
    basic_pro_diag[1]=neutral;
    basic_pro_diag[2]=angle-neutral;
    basic_pro_last_tick=now;
    float speed=((float)left_speed-(float)right_speed)*.5f; /* 统一前进方向的平均轮速，度/秒；右轮原始前进速度为负 */
    bool startup_trim_ready=false;
    if(!basic_pro_control_ready){
        bool centered=fabsf((float)rc->rc.ch[0])<=30 && fabsf((float)rc->rc.ch[1])<=30 && /* 起身后操纵回中判断，四个相关通道均须在正负30内 */
            fabsf((float)rc->rc.ch[3])<=30 && fabsf((float)rc->rc.ch[4])<=30;
        bool stationary=fabsf(angle-neutral)<3.0f && fabsf(pitch_rate)<.12f &&
            fabsf(speed)<8.0f && abs(left_speed)<15 && abs(right_speed)<15 && fabsf(yaw_rate)<15.0f;
        const bool rear_settling=basic_pro_start_phase==2U && !basic_pro_start_front;
        const bool pose_settled=basic_pro_start_pose_settled(angle-neutral,pitch_rate,yaw_rate);
        const float max_wheel_dps=fmaxf(abs(left_speed),abs(right_speed));
        const bool startup_near_stationary=basic_pro_start_near_stationary(&basic_pro_start_guard,
            max_wheel_dps,pose_settled,rear_settling,dt);
        startup_trim_ready=startup_near_stationary || (rear_settling &&
            basic_pro_rear_settle_trim_ready(&basic_pro_start_guard,max_wheel_dps,pose_settled));
        basic_pro_start_settle_diag[0]=(float)(uint32_t)(now-basic_pro_start_guard.settle_started);
        basic_pro_start_settle_diag[1]=basic_pro_start_guard.settle_wheel_dps;
        basic_pro_start_settle_diag[2]=startup_near_stationary ? 1.0f : 0.0f;
        basic_pro_start_settle_diag[3]=stationary ? 1.0f : 0.0f;
        if(basic_pro_start_settle_expired(&basic_pro_start_guard,now,stationary,startup_near_stationary)) {
            basic_pro_stop(ROBOT_FAULT_STARTUP_TIMEOUT);return;
        }
        if(centered && stationary){
            if(!basic_pro_control_settling){basic_pro_control_settling=true;basic_pro_control_settle_tick=now;}
            if((uint32_t)(now-basic_pro_control_settle_tick)>=300U)basic_pro_control_ready=1; /* 回中且静稳持续300ms后开放操纵 */
        }else basic_pro_control_settling=false;
    }
    /* Ignore commands moved during righting until the centered stationary handover is complete. */
    float stick=basic_pro_control_ready ? basic_pro_rc(rc->rc.ch[1]) : 0.0f; /* 使用遥控接收模块已校验的前后杆量 */
    bool driving=stick!=0.0f;
    bool steering=basic_pro_control_ready && fabsf((float)rc->rc.ch[0])>BASIC_PRO_STEER_DEADBAND;
#if BASIC_LEG_HEIGHT_CONTROL
    /* 升降改变支撑几何，舍弃旧高度的静稳补偿。 */
    if (fabsf((float)rc->rc.ch[3]) > 80.0f || fabsf(dm_leg_height_motion_diag[1]) >= .10f)
        basic_pro_parked_integral = 0.0f;
#endif
    if(!driving && basic_pro_drive_input && !steering){
        basic_pro_braking=true;basic_pro_brake_tick=now;basic_pro_brake_settling=false;
        basic_pro_rear_capture_braking=false;
        basic_pro_speed_filter=0;
        basic_pro_speed_integral=basic_pro_parked_integral;
    }
    if(driving || steering){basic_pro_braking=false;basic_pro_rear_capture_braking=false;}
    if(basic_pro_braking){
        if(fabsf(speed)<20.0f){ /* 松杆制动低速稳定判定，平均轮速低于20度/秒 */
            if(!basic_pro_brake_settling){basic_pro_brake_settling=true;basic_pro_brake_settle_tick=now;}
        }else basic_pro_brake_settling=false;
        if((uint32_t)(now-basic_pro_brake_tick)>=2000U || /* 松杆制动最长2秒，避免长期停留在快速制动状态 */
           (basic_pro_brake_settling && (uint32_t)(now-basic_pro_brake_settle_tick)>=200U))basic_pro_braking=false; /* 低速稳定持续200ms后退出快速制动 */
    }
    if(!basic_pro_braking)basic_pro_rear_capture_braking=false;
    bool leg_idle=true;
#if BASIC_LEG_HEIGHT_CONTROL
    leg_idle=fabsf((float)rc->rc.ch[3])<=80 && isfinite(dm_leg_height_motion_diag[1]) && fabsf(dm_leg_height_motion_diag[1])<.10f;
#endif
    bool idle_eligible=basic_pro_control_ready && basic_pro_start_phase!=1U && !driving && !steering && !basic_pro_braking && leg_idle &&
        fabsf((float)rc->rc.ch[4])<=30 && fabsf(speed)<BASIC_PRO_IDLE_MAX_SPEED_DPS && fabsf(pitch_rate)<.15f && fabsf(angle-neutral)<5.0f && fabsf(roll)<5.0f && fabsf(yaw_rate)<15.0f;
    bool idle_holding=basic_idle_gate_update(&basic_pro_idle_gate,now,idle_eligible); /* 没有行驶/转向/调腿且车体静稳后，保留小幅速度积分抵消持续漂移 */
    bool idle_preserving=basic_pro_control_ready && basic_pro_start_phase!=1U && !driving && !steering && !basic_pro_braking;
    bool idle_freezing=idle_preserving && !idle_holding;
    basic_pro_idle_integral_mode=idle_holding ? 2U : (idle_freezing ? 1U : 0U);
    basic_pro_idle_hold_diag[0]=idle_holding ? 1.0f : 0.0f;
    basic_pro_idle_hold_diag[1]=basic_pro_idle_gate.pending ? (float)(uint32_t)(now-basic_pro_idle_gate.since) : 0;
    /* 小杆保留原分辨率，大杆提高轮速请求斜率，普通行驶不按固定轮速钳位。 */
    float drive_magnitude=fmaxf(0.0f,fabsf(stick)-10.0f);
    float speed_target=copysignf(drive_magnitude+.5f*fmaxf(0.0f,drive_magnitude-300.0f),stick);
    /* 只在无前后/转向杆输入时闭合位置外环，速度环仍统一负责平衡。 */
    float parked_yaw_delta=yaw_angle-basic_pro_heading_reference;
    float parked_yaw_error=atan2f(sinf(parked_yaw_delta),cosf(parked_yaw_delta));
    bool position_safe = basic_pro_control_ready && !basic_pro_braking && leg_idle &&
          fabsf(angle-neutral)<5.0f && fabsf(roll)<5.0f &&
          fabsf(pitch_rate)<.35f && fabsf(yaw_rate)<20.0f && fabsf(parked_yaw_error)<.26f;
    float position_speed=wheel_position_update(&basic_pro_position_hold,
        move->motomeasure1->ecd,move->motomeasure2->ecd,driving || steering,
        idle_holding && fabsf(speed)<5.0f && position_safe,position_safe,dt);
    if (!driving && !steering) speed_target=position_speed;
    wheel_position_hold_diag[0]=basic_pro_position_hold.anchored ? 1.0f : 0.0f;
    wheel_position_hold_diag[1]=basic_pro_position_hold.error_deg;
    wheel_position_hold_diag[2]=position_speed;
    wheel_position_hold_diag[3]=basic_pro_position_hold.outside_range ? 1.0f : 0.0f;
    bool straight_drive = driving && !steering;
    float straight_direction = copysignf(1.0f,stick);
    if (straight_drive && (!basic_pro_straight_active || basic_pro_last_drive_direction!=straight_direction)) {
        basic_pro_heading_reference=yaw_angle;
        basic_pro_heading_integral=0.0f;
        basic_pro_straight_lateral=0.0f;
        basic_pro_straight_speed=(wheel_straight_speed_pid_t){0};
        basic_pro_obstacle=(wheel_obstacle_t){0};
    }
    basic_pro_straight_active=straight_drive;
    float straight_heading_delta=yaw_angle-basic_pro_heading_reference;
    float straight_heading_error=atan2f(sinf(straight_heading_delta),cosf(straight_heading_delta))*57.295779513f;
    float operator_target = speed_target;
    /* 越障检测在行驶方向坐标中工作，右轮反馈电流仍沿用电机安装极性。 */
    const float left_travel_speed=straight_direction*left_speed;
    const float right_travel_speed=-straight_direction*right_speed;
    wheel_obstacle_input_t obstacle_input = {
        .left_speed=left_travel_speed,
        .right_speed=right_travel_speed,
        .left_command=straight_direction*basic_pro_diag[8],
        .right_command=-straight_direction*basic_pro_diag[9],
        .left_current=straight_direction*move->motomeasure1->given_current,
        .right_current=straight_direction*move->motomeasure2->given_current,
        .yaw_rate=straight_direction*yaw_rate,
        .heading_error=straight_direction*straight_heading_error,
        .balance_error=basic_pro_cascade_diag[2],
        .requested_speed=fabsf(operator_target)
    };
    unsigned obstacle_mode=wheel_obstacle_update(&basic_pro_obstacle,now,straight_drive,&obstacle_input);
    float platform_pitch=(move->chassis_INS_angle[1]-BODY_LEVEL_PITCH_ZERO_RAD)*57.295779513f;
    bool straight_tracking=straight_drive &&
        fabsf(platform_pitch)<8.0f && fabsf(obstacle_input.balance_error)<3.5f &&
        fabsf(straight_heading_error)<20.0f && fabsf(yaw_rate)<35.0f &&
        wheel_straight_rolling(left_travel_speed,right_travel_speed,operator_target);
    if (straight_tracking)
        basic_pro_straight_lateral=wheel_straight_lateral_update(basic_pro_straight_lateral,straight_direction*speed,straight_heading_error,dt);
    else if (!straight_drive)
        basic_pro_straight_lateral=0.0f;
    bool record_heading_peak=straight_drive && fabsf(straight_heading_error)>wheel_heading_pursuit_diag[0];
    if (straight_drive) {
        wheel_heading_pursuit_diag[0]=fmaxf(wheel_heading_pursuit_diag[0],fabsf(straight_heading_error));
        wheel_heading_pursuit_diag[2]=operator_target;
    }
    wheel_straight_diag[0]=operator_target;
    wheel_straight_diag[1]=speed;
    wheel_straight_diag[3]=straight_tracking ? 1.0f : 0.0f;
    wheel_straight_diag[4]=basic_pro_straight_lateral;
    wheel_straight_diag[2]=speed_target;
    wheel_obstacle_diag[0] = (float)basic_pro_obstacle.side;
    wheel_obstacle_diag[1] = (float)obstacle_mode;
    wheel_obstacle_diag[2] = operator_target;
    wheel_obstacle_diag[3] = speed_target;
    if (driving) {
        if (basic_pro_last_drive_direction*straight_direction<0.0f) basic_pro_speed_integral=0.0f;
        basic_pro_last_drive_direction=straight_direction;
    }
    float braking_fraction=basic_pro_clip((fabsf(speed)-20.0f)/80.0f,0,1); /* 制动增益在20至100度/秒之间渐变，80为过渡宽度 */
    float fast_p=rear_capture_fast_p(speed,basic_pro_rear_capture_braking,BASIC_PRO_RELEASE_FAST_P,BASIC_PRO_REAR_CAPTURE_BRAKE_P);
    float release_p=BASIC_PRO_LEAN_SPEED_P+(basic_pro_braking ? (fast_p-BASIC_PRO_LEAN_SPEED_P)*braking_fraction : 0.0f); /* 松杆速度P，在低速普通增益与高速制动增益之间插值 */
    float lean_speed_p = release_p;
    if (driving) {
        /* 前后共用速度环比例曲线：70至140度/秒之间按目标轮速幅值插值。 */
        const float low_speed_p = 0.020f;
        float weight = basic_pro_clip((fabsf(speed_target) - 70.0f) / 70.0f, 0.0f, 1.0f);
        lean_speed_p = low_speed_p + weight * (BASIC_PRO_ACTIVE_LEAN_SPEED_P - low_speed_p);
    }

    if (position_speed != 0.0f) lean_speed_p = .025f;
    float lean_slew=basic_pro_braking ? BASIC_PRO_RELEASE_LEAN_SLEW : 8.0f; /* 普通目标倾角变化率8度/秒；制动阶段使用配置值 */
    /* 手动行驶及松杆制动都以最近的行驶方向镜像倾角余量。 */
    bool drive_release = basic_pro_braking && !basic_pro_rear_capture_braking &&
        basic_pro_last_drive_direction != 0.0f;
    bool reverse_lean = (driving || drive_release) && basic_pro_last_drive_direction < 0.0f;
    const float lean_min = reverse_lean ? -BASIC_PRO_MAX_LEAN_DEG : BASIC_PRO_MIN_LEAN_DEG;
    const float lean_max = reverse_lean ? -BASIC_PRO_MIN_LEAN_DEG : BASIC_PRO_MAX_LEAN_DEG;
    /* 松杆后若沿原方向仍高于100度/秒，目标倾角以最高20度/秒回到中立角。 */
    float travel_lean = basic_pro_last_drive_direction * basic_pro_speed_output;
    if (drive_release && basic_pro_last_drive_direction * speed > 100.0f && travel_lean < 0.0f) {
        float extra_slew = fmaxf(0.0f, -travel_lean / dt - lean_slew);
        lean_slew += fminf(4.0f, extra_slew);
    }
    basic_pro_target_speed = speed_target; /* 轮速目标本周期生效，保留平衡目标倾角的变化率。 */
    /* With negative balance P, positive velocity feedback creates the backward
     * lean needed to slow forward motion. This is an inverted pendulum outer
     * loop, not a standalone wheel torque/speed servo. */
    float speed_error=speed-basic_pro_target_speed; /* 速度误差=实际减目标，单位度/秒；符号与负平衡P配套 */
    basic_pro_drive_input=driving;
    float alpha=basic_pro_clip(dt/(.04f+dt),0,1); /* 一阶速度误差低通系数；0.04秒为时间常数 */
    basic_pro_speed_filter+=alpha*(speed_error-basic_pro_speed_filter);
    /* Outer loop output is an angle in degrees, never a second motor command.
     * error=actual-target; a negative angle request initiates forward travel.
     * Integral state is degree-seconds (not the old 1.4/sample integer scale). */
    /* 快速制动结束后，用小幅零速积分收掉起身低速残余滚动。 */
    bool startup_zero_speed_trim=!basic_pro_control_ready && startup_trim_ready && !basic_pro_braking;
    basic_pro_start_settle_diag[4]=startup_zero_speed_trim ? 1.0f : 0.0f;
    float base_integral=basic_brake_integral_base(basic_pro_speed_integral,dt,driving,
        idle_holding||startup_zero_speed_trim,idle_preserving,basic_pro_braking,basic_pro_parked_integral);
    float integral_limit_deg=(idle_holding||idle_preserving||startup_zero_speed_trim) ?
        BASIC_PRO_IDLE_I_LIMIT_DEG : BASIC_PRO_MAX_ABS_LEAN_DEG;
    float trial=basic_pro_clip(basic_brake_integral_trial(base_integral,basic_pro_speed_filter,dt,idle_freezing,basic_pro_braking),-integral_limit_deg/BASIC_PRO_LEAN_SPEED_I,integral_limit_deg/BASIC_PRO_LEAN_SPEED_I); /* 试算速度误差积分并限幅，避免目标倾角积分饱和 */
    float requested=lean_speed_p*basic_pro_speed_filter+BASIC_PRO_LEAN_SPEED_I*trial; /* 速度外环PI输出未限幅目标倾角，度，不是第二路电机指令 */
    float bounded=basic_pro_clip(requested,lean_min,lean_max); /* 将速度外环倾角限制在配置的前后倾角范围，度 */
    float achievable=basic_pro_speed_output+basic_pro_clip(bounded-basic_pro_speed_output,-lean_slew*dt,lean_slew*dt); /* 考虑倾角变化率后，本周期实际可实现的目标倾角，度 */
    float projected_common=BASIC_PRO_BALANCE_P*(angle-neutral-achievable)+BASIC_PRO_BALANCE_D*(-pitch_rate);
    bool motor_limited=fabsf(projected_common)>(2048.0f-BASIC_PRO_YAW_OUTPUT_LIMIT) && projected_common*basic_pro_speed_filter>0; /* 按单轮最大2048原始力矩预留转向预算，判断是否应停止积分累积 */
    if(!motor_limited && ((requested-achievable)*basic_pro_speed_filter<=0 || fabsf(requested-achievable)<.0001f)) /* 积分抗饱和：目标与可实现倾角误差小于0.0001度视为一致 */
        basic_pro_speed_integral=trial;
    else basic_pro_speed_integral=base_integral;
    /* 轮速低于5度/秒、俯仰角速度低于2度/秒且持续静稳后才更新停车基准。 */
    bool parked = idle_holding && fabsf(speed) < 5.0f && fabsf(pitch_rate) < .034906585f;
    if (basic_idle_gate_update(&basic_pro_parked_gate, now, parked))
        basic_pro_parked_integral = basic_pro_speed_integral;
    requested=lean_speed_p*basic_pro_speed_filter+BASIC_PRO_LEAN_SPEED_I*basic_pro_speed_integral;
    bounded=basic_pro_clip(requested,lean_min,lean_max);
    basic_pro_speed_output+=basic_pro_clip(bounded-basic_pro_speed_output,-lean_slew*dt,lean_slew*dt);
    basic_pro_idle_hold_diag[2]=BASIC_PRO_LEAN_SPEED_I*basic_pro_speed_integral;basic_pro_idle_hold_diag[3]=integral_limit_deg;
    float angle_target=neutral+basic_pro_speed_output; /* 串级目标俯仰角=中立角+速度外环倾角，度 */
    float speed_out=-BASIC_PRO_BALANCE_P*basic_pro_speed_output; /* telemetry: equivalent contribution */
    float steer=basic_pro_control_ready ? basic_pro_clip((float)rc->rc.ch[0],-660.0f,660.0f) : 0.0f; /* 通道0转向杆原始量，满量程正负660，起身未就绪时屏蔽 */
    float yaw_target=0;
    if(fabsf(steer)>BASIC_PRO_STEER_DEADBAND){
        float stick_fraction=(fabsf(steer)-BASIC_PRO_STEER_DEADBAND)/(660.0f-BASIC_PRO_STEER_DEADBAND); /* 转向杆扣除配置死区后归一化，0至1 */
        float response=stick_fraction*(1.6f-0.6f*stick_fraction); /* 转向非线性响应曲线，小杆增强，满杆仍为1 */
        yaw_target=-copysignf(response,steer)*BASIC_PRO_MAX_YAW_TARGET_DPS;
    }
    /* Left-forward/right-slow turns measured yaw negative on this vehicle.
     * A negative heading error must reduce left and increase right torque. */
    if(yaw_target!=0.0f)basic_pro_heading_reference=yaw_angle;
    float heading_delta=yaw_angle-basic_pro_heading_reference; /* 航向保持参考角，rad */
    float heading_error=atan2f(sinf(heading_delta),cosf(heading_delta))*57.295779513f; /* 航向差归一化到负180至正180度，避免跨圈跳变 */
    bool manual_yaw=yaw_target!=0.0f;
    float yaw_gain=manual_yaw ? BASIC_PRO_ACTIVE_YAW_P : BASIC_PRO_YAW_P;
    float auto_yaw_target=manual_yaw ? 0.0f : wheel_heading_rate_target(heading_error,yaw_gain);
    float rate_out=yaw_gain*(yaw_rate-(manual_yaw ? yaw_target : auto_yaw_target));
    float path_error=straight_tracking ?
        wheel_straight_path_error(heading_error,basic_pro_straight_lateral) : heading_error;
    bool straight_pid=straight_drive && !manual_yaw;
    if (straight_pid) auto_yaw_target=wheel_straight_yaw_rate_target(path_error);
    if(yaw_target!=0.0f){
        float yaw_error_rate=yaw_rate-yaw_target; /* 偏航速度误差=实际减目标，度/秒 */
        float trial_i=basic_pro_clip(basic_pro_yaw_integral+BASIC_PRO_STEER_I*yaw_error_rate*dt,
            -BASIC_PRO_STEER_I_LIMIT,BASIC_PRO_STEER_I_LIMIT);
        float requested_yaw=rate_out+trial_i;
        float mixed_common=BASIC_PRO_BALANCE_P*(angle-angle_target)+BASIC_PRO_BALANCE_D*(-pitch_rate);
        bool output_limited=fabsf(requested_yaw)>BASIC_PRO_YAW_OUTPUT_LIMIT || fabsf(mixed_common)+fabsf(requested_yaw)>2048.0f; /* 转向上限及平衡加转向单轮2048预算共同约束，防止积分累积 */
        if(!output_limited || requested_yaw*yaw_error_rate<0)basic_pro_yaw_integral=trial_i;
    }else{
        basic_pro_yaw_integral+=basic_pro_clip(-basic_pro_yaw_integral,
            -BASIC_PRO_STEER_I_RELEASE_RATE*dt,BASIC_PRO_STEER_I_RELEASE_RATE*dt);
    }
    float common=BASIC_PRO_BALANCE_P*(angle-angle_target)+BASIC_PRO_BALANCE_D*(-pitch_rate);
    float yaw_budget=BASIC_PRO_YAW_OUTPUT_LIMIT;
    float remaining_yaw_budget=fmaxf(0.0f,2048.0f-fabsf(common));
    if (!manual_yaw) yaw_budget=fminf(straight_pid ? STRAIGHT_FAST_WHEEL_YAW_MAX : yaw_budget,remaining_yaw_budget);
    wheel_fast_brake_diag[0]=0.0f;
    if (straight_pid) {
        float target_left,target_right;
        wheel_straight_targets(speed_target,yaw_rate-auto_yaw_target,&target_left,&target_right);
        wheel_heading_pursuit_diag[1]=fmaxf(wheel_heading_pursuit_diag[1],fabsf(target_left-speed_target));
        float previous_integral=basic_pro_straight_speed.integral;
        rate_out=wheel_straight_speed_pid(&basic_pro_straight_speed,target_left,target_right,
            left_speed,-right_speed,yaw_budget,dt);
        float left_travel_target=straight_direction*target_left;
        float right_travel_target=straight_direction*target_right;
        bool reversing=fminf(left_travel_target,right_travel_target)<0.0f;
        if (reversing && !basic_pro_heading_reversing) wheel_heading_pursuit_diag[3]+=1.0f;
        basic_pro_heading_reversing=reversing;
        /* 反转是航向闭环的明确请求。此时按共同力矩的剩余预算分配差动力矩。 */
        bool can_supplement=fabsf(platform_pitch)<8.0f && fabsf(angle-angle_target)<3.8f &&
            fabsf(pitch_rate*57.295779513f)<35.0f && fabsf(roll-BODY_LEVEL_ROLL_ZERO_RAD*57.295779513f)<4.0f;
        if (reversing || can_supplement) {
            float brake_request;
            rate_out=straight_direction*wheel_straight_fast_wheel_brake(left_travel_speed,right_travel_speed,
                left_travel_target,right_travel_target,straight_direction*(yaw_rate-auto_yaw_target),
                straight_direction*common,remaining_yaw_budget,straight_direction*rate_out,&brake_request);
            if (brake_request!=0.0f) {
                wheel_fast_brake_diag[0]=brake_request;
                wheel_fast_brake_diag[1]=fmaxf(wheel_fast_brake_diag[1],fabsf(brake_request));
                wheel_fast_brake_diag[2]=fmaxf(wheel_fast_brake_diag[2],fmaxf(left_travel_speed,right_travel_speed));
                wheel_fast_brake_diag[3]+=1.0f;
            }
        }
        if (fabsf(speed_target)>=12.0f) {
            float original_yaw=rate_out;
            rate_out=straight_direction*wheel_straight_standstill_mix(straight_direction*common,
                straight_direction*original_yaw,left_travel_speed,right_travel_speed,
                obstacle_input.heading_error,obstacle_input.yaw_rate,fabsf(speed_target));
            if (rate_out!=original_yaw && (basic_pro_straight_speed.integral-previous_integral)*original_yaw>0.0f)
                basic_pro_straight_speed.integral=previous_integral;
            if (fabsf(rate_out-original_yaw)>fabsf(wheel_standstill_mix_diag[9]-wheel_standstill_mix_diag[8])) {
                wheel_standstill_mix_diag[0]=(float)now;
                wheel_standstill_mix_diag[1]=stick;
                wheel_standstill_mix_diag[2]=speed_target;
                wheel_standstill_mix_diag[3]=left_speed;
                wheel_standstill_mix_diag[4]=-right_speed;
                wheel_standstill_mix_diag[5]=straight_heading_error;
                wheel_standstill_mix_diag[6]=yaw_rate;
                wheel_standstill_mix_diag[7]=common;
                wheel_standstill_mix_diag[8]=original_yaw;
                wheel_standstill_mix_diag[9]=rate_out;
            }
        }
        wheel_straight_pid_diag[0]=target_left;
        wheel_straight_pid_diag[1]=target_right;
        wheel_straight_pid_diag[2]=left_speed;
        wheel_straight_pid_diag[3]=-right_speed;
        wheel_straight_pid_diag[4]=rate_out;
        wheel_straight_pid_diag[5]=wheel_fast_brake_diag[0]!=0.0f ? 2.0f : 1.0f;
        wheel_straight_pid_diag[6]=.5f*((target_left-left_speed)-(target_right+right_speed));
        wheel_straight_pid_diag[7]=basic_pro_straight_speed.integral;
    }else{
        basic_pro_straight_speed=(wheel_straight_speed_pid_t){0};
        basic_pro_heading_reversing=false;
        for (unsigned i=0;i<8U;i++) wheel_straight_pid_diag[i]=0.0f;
    }
    bool trim_allowed=!straight_pid && !manual_yaw && ((!driving && fabsf(speed)<25.0f) || straight_tracking) &&
        !basic_pro_braking && leg_idle && basic_pro_control_ready &&
        fabsf(yaw_rate)<15.0f && fabsf(heading_error)<12.0f &&
        fabsf(angle-angle_target)<2.0f;
    if (straight_pid || manual_yaw) basic_pro_heading_integral=0.0f;
    float auto_rate_error=yaw_rate-auto_yaw_target;
    float heading_trim=wheel_heading_trim(&basic_pro_heading_integral,auto_rate_error,
        path_error,rate_out+basic_pro_yaw_integral,yaw_budget,dt,trim_allowed);
    float yaw_out=straight_pid ? rate_out :
        basic_pro_clip(rate_out+basic_pro_yaw_integral+heading_trim,-yaw_budget,yaw_budget);
    wheel_heading_cascade_diag[0]=auto_yaw_target;
    wheel_heading_cascade_diag[1]=manual_yaw ? yaw_rate-yaw_target : auto_rate_error;
    wheel_heading_cascade_diag[2]=heading_trim;
    wheel_heading_cascade_diag[3]=yaw_budget;
    basic_pro_turn_i=basic_pro_yaw_integral;
    basic_pro_heading_diag[0]=yaw_angle*57.295779513f;
    basic_pro_heading_diag[1]=basic_pro_heading_reference*57.295779513f;
    basic_pro_heading_diag[2]=heading_error;basic_pro_heading_diag[3]=yaw_target;
    basic_pro_heading_diag[4]=heading_trim;basic_pro_heading_diag[5]=rate_out;
    float balance_out=BASIC_PRO_BALANCE_P*(angle-neutral)+BASIC_PRO_BALANCE_D*(-pitch_rate);
    /* A single inner attitude controller owns the common wheel torque. */
    float total=BASIC_PRO_BALANCE_P*(angle-angle_target)+BASIC_PRO_BALANCE_D*(-pitch_rate); /* 唯一的内环共同平衡力矩；速度环通过目标倾角参与，原始值 */
    basic_pro_level_motion[0] = basic_pro_braking ? 1.0f : 0.0f;
    basic_pro_level_motion[1] = speed_target;
    basic_pro_level_motion[2] = basic_pro_speed_output - BASIC_PRO_LEAN_SPEED_I * basic_pro_speed_integral;
    basic_pro_cascade_diag[0]=basic_pro_speed_output;basic_pro_cascade_diag[1]=angle_target;
    basic_pro_cascade_diag[2]=angle-angle_target;basic_pro_cascade_diag[3]=BASIC_PRO_LEAN_SPEED_I*basic_pro_speed_integral;
    basic_pro_cascade_diag[4]=requested;basic_pro_cascade_diag[5]=total;
    /* Monitor accumulated forward progress rather than resetting on each
     * noisy speed spike. A stalled drive request must not hold a lean forever. */
    float direction=basic_pro_target_speed>=0 ? 1.0f : -1.0f;
    if(driving && fabsf(basic_pro_target_speed)>=30.0f){ /* 仅目标轮速至少30度/秒时执行无运动保护 */
        if(!basic_pro_progress_active || direction!=basic_pro_progress_direction){
            basic_pro_progress_active=true;basic_pro_progress_tick=now;
            basic_pro_progress=0;basic_pro_progress_direction=direction;
        }
        basic_pro_progress+=direction*speed*dt;
        basic_pro_drive_monitor[0]=(float)(uint32_t)(now-basic_pro_progress_tick);
        basic_pro_drive_monitor[1]=basic_pro_progress;
        if((uint32_t)(now-basic_pro_progress_tick)>=5000U){ /* 每5秒检查一次沿行驶目标方向的轮转进展 */
            if(basic_pro_progress<12.0f){basic_pro_stop(ROBOT_FAULT_NO_PROGRESS);return;} /* 5秒累计同向轮转不足12度则停止，避免持续倾斜堵转 */
            basic_pro_progress_tick=now;basic_pro_progress=0;
        }
    }else basic_pro_progress_active=false;
    int16_t left=(int16_t)basic_pro_clip(total+yaw_out,-2048,2048); /* 左轮共同平衡加转向，单轮A1原始力矩限正负2048 */
    int16_t right=(int16_t)basic_pro_clip(-(total-yaw_out),-2048,2048); /* 右轮安装方向相反，混合后取反，单轮限正负2048 */
    float travel_command=straight_direction*(basic_pro_obstacle.side==1U ? left : -right);
    float boost=wheel_obstacle_boost(&basic_pro_obstacle,obstacle_mode,now,&obstacle_input,
        travel_command,pitch_rate*57.295779513f,roll-BODY_LEVEL_ROLL_ZERO_RAD*57.295779513f);
    int16_t signed_boost=(int16_t)(straight_direction*boost);
    if (basic_pro_obstacle.side==1U) left+=signed_boost;
    if (basic_pro_obstacle.side==2U) right-=signed_boost;
    wheel_obstacle_boost_diag[0] = (float)basic_pro_obstacle.side;
    wheel_obstacle_boost_diag[1] = boost;
    if (record_heading_peak) {
        wheel_heading_peak_sample[0]=(float)now;
        wheel_heading_peak_sample[1]=straight_heading_error;
        wheel_heading_peak_sample[2]=yaw_rate;
        wheel_heading_peak_sample[3]=operator_target;
        wheel_heading_peak_sample[4]=wheel_straight_pid_diag[0];
        wheel_heading_peak_sample[5]=wheel_straight_pid_diag[1];
        wheel_heading_peak_sample[6]=left_speed;
        wheel_heading_peak_sample[7]=-right_speed;
        wheel_heading_peak_sample[8]=left;
        wheel_heading_peak_sample[9]=-right;
        wheel_heading_peak_control[0]=platform_pitch;
        wheel_heading_peak_control[1]=angle-angle_target;
        wheel_heading_peak_control[2]=pitch_rate*57.295779513f;
        wheel_heading_peak_control[3]=roll-BODY_LEVEL_ROLL_ZERO_RAD*57.295779513f;
        wheel_heading_peak_control[4]=common;
        wheel_heading_peak_control[5]=remaining_yaw_budget;
        wheel_heading_peak_control[6]=wheel_fast_brake_diag[0];
        wheel_heading_peak_control[7]=basic_pro_heading_reversing ? 1.0f : 0.0f;
    }
    move->givecurrent1=left;move->givecurrent2=-right;
    basic_pro_diag[4]=speed;basic_pro_diag[5]=basic_pro_target_speed;basic_pro_diag[6]=speed_out;
    basic_pro_diag[7]=yaw_out;basic_pro_diag[8]=left;basic_pro_diag[9]=right;
    basic_pro_diag[11]=balance_out;basic_pro_diag[12]=basic_pro_speed_filter;
    basic_pro_diag[13]=(-BASIC_PRO_BALANCE_P*BASIC_PRO_LEAN_SPEED_I/.03f)*basic_pro_speed_integral;basic_pro_diag[14]=yaw_rate;basic_pro_diag[15]=basic_pro_trim; /* 0.03仅用于旧积分等效诊断换算，不是当前速度积分增益 */
    bool a=send_9025torque_control_command(1,left),b=send_9025torque_control_command(3,right);
    if(!a || !b){basic_pro_stop(ROBOT_FAULT_WHEEL_CAN);return;}
    wheel_basic_status_poll();
}
#endif
