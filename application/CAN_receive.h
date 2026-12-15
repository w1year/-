#include <stdbool.h>
#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H
void wheel_basic_status_poll(void);
void wheel_basic_trace_begin(void);
void wheel_basic_trace_freeze(void);

#include "struct_typedef.h"

// 定义底盘 CAN 总线
#define CHASSIS_CAN hcan1
#define GIMBAL_CAN hcan2
// 定义 CAN 消息 ID 枚举类型
typedef enum {
    CAN_M1_1_ID = 1,
    CAN_M1_2_ID = 2,
    CAN_M1_3_ID = 3,
    CAN_M1_4_ID = 4,

    CAN_mf9025_ALL_ID = 0x280,
    CAN_mf9025_1_ID = 0x141,
    CAN_mf9025_2_ID = 0x143,
	
		CAN_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
	
		CAN_YAW_MOTOR_ID = 0x205,
    CAN_PIT_MOTOR_ID = 0x206,
    CAN_TRIGGER_MOTOR_ID = 0x207,
    CAN_GIMBAL_ALL_ID = 0x1FF,
	
} can_msg_id_e;

// 定义电机测量结构体
typedef struct {
    int16_t speed_rpm;      // 转速（RPM）
    int16_t given_current;  // 设定电流
    uint8_t temperate;      // 温度
	
		int16_t last_ecd;
		uint16_t ecd;
		can_msg_id_e motor;
	
		int16_t NX_given_current_P;
	  int16_t NX_given_current_Y;
	  uint8_t flag;
} motor_measure_t;

// 声明发送底盘命令的函数
extern void wheel_feedback_monitor_tick(void);
/* 9025 speed_rpm contains raw degrees/second, not RPM. */
extern void CAN_cmd_chassis(int iqControl_1, int iqControl_2);

// 声明获取底盘电机测量数据指针的函数
extern bool wheel_control_feedback_ready(void);
extern const motor_measure_t *get_chassis_motor_measure_point(uint8_t i);

// 声明发送电机控制命令的函数
extern bool send_9025motor_enable_command(uint8_t motor_id);
extern bool send_9025torque_control_command(uint8_t motor_id, int16_t iqControl);

extern bool send_9025motor_off_command(uint8_t motor_id);

extern void CAN_cmd_gimbal(int16_t yaw, int16_t pitch, int16_t shoot, int16_t rev);

extern const motor_measure_t *get_yaw_gimbal_motor_measure_point(void);

extern const motor_measure_t *get_pitch_gimbal_motor_measure_point(void);

extern const motor_measure_t *get_trigger_motor_measure_point(void);

extern void CAN_cmd_NX(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);

extern const motor_measure_t *getNX_point(void);

#endif

/* Exclusive A2 basic controller helpers; shared bounded CAN sender. */
bool wheel_basic_speed_prepare(void);
bool wheel_basic_speed_restore(void);
bool send_9025speed_control_command(uint8_t motor_id, int32_t centidps, int16_t iq_limit);
