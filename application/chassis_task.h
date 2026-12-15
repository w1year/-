#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include "struct_typedef.h"
#include "CAN_receive.h"
#include "remote_control.h"

// 机械角度的固定设置值
#define Mechanical_angle  1.0f//0.85f

// 平衡控制的比例系数
#define balance_KP  -80//110//-180

// 平衡控制的微分系数
#define balance_KD  820//750

// 速度控制的比例系数
#define velocity_KP  2.25//1.8//3.22

// 速度控制的积分系数
#define velocity_KI  velocity_KP/200  //0.004 //0.09

// 转向控制的比例系数
#define turn_Kp  5//2.3 //3.65

// 转向控制的积分系数
#define turn_KI turn_Kp/200//0.55

// 任务开始空闲一段时间
#define CHASSIS_TASK_INIT_TIME 600

// 速度的遥控器通道号码
#define CHASSIS_SPEED_CHANNEL 1

// 速度缩放因子
#define Speed_scaling_factor  6

// 方向的遥控器通道号码
#define CHASSIS_TURN_CHANNEL 0

//方向缩放因子
#define Directional_scaling_factor -0.3

// 摇杆死区
#define CHASSIS_RC_DEADLINE 10

// 底盘任务控制间隔 10ms
#define CHASSIS_CONTROL_TIME_MS 10
#define CHASSIS_ANGLE_RATE_MAX_GAP_MS 100U
#define CHASSIS_BALANCE_MAX_TILT_RAD 0.35f /* About 20 degrees from the configured neutral. */
#define CHASSIS_TORQUE_PROTOCOL_LIMIT 2048.0f

//速度积分限制
#define Speed_Integral_Limitation 80000


//转向积分限制
#define Turn_Integral_Limitation 80000

//速度输出限制
#define Speed_Outout_Limitation 10000

//转向输出限制
#define Turn_Outout_Limitation 4000

//安全角度
#define Safe_Angle 90



typedef struct
{
    const RC_ctrl_t *chassis_RC;         // 底盘使用的遥控器指针
		const fp32 *carangle;                //实际小车角度
		const fp32 *carlength;                //实际小车角度
		fp32 lastcarangle;            //上一次小车角度  用于计算角速度及一阶低通滤波
		fp32 caranglespeed;           //小车倾倒角速度
    const fp32 *chassis_INS_angle;       // 获取欧拉角，0:yaw, 1:pitch, 2:roll 单位 rad
    const fp32 *chassis_gyro_data;       // 获取角速度，0:x轴, 1:y轴, 2:roll轴 单位 rad/s
    const motor_measure_t *motomeasure1; // 底盘电机信息
    const motor_measure_t *motomeasure2; // 底盘电机信息
    uint32_t angle_sample_tick;
    uint8_t angle_rate_valid;
    int givecurrent1;
    int givecurrent2;
} chassis_move_t;

// 底盘任务函数声明
extern void chassis_task(void const *pvParameters);

#endif
