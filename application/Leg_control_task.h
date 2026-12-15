#ifndef LEG_CONTROL_TASK_H
#define LEG_CONTROL_TASK_H
#include <stdbool.h>
#include "struct_typedef.h"
#include "CAN_receive.h"
#include "remote_control.h"
#include "cybergear.h"

// 摇杆死区
#define leg_CHASSIS_RC_DEADLINE 10 /* 旧腿控遥控死区，原始量；V35调腿死区在leg_height_control.h中为80 */

// 小米电机转速
#define MI_max_xpeed 30 /* 旧小米电机速度参数，V35达妙路径不使用 */

//腿的最大伸长长度
#define Max_leg_length 425 /* 旧腿控最大长度mm，V35不用此界限 */

//腿的最小伸长长度
#define Min_leg_length 140 /* 旧腿控最小长度mm，V35不用此界限 */

// 机械角度的固定设置值
#define min_leg_length 142 /* 旧腿控几何辅助长度mm，V35不用此界限 */

//腿长的缩放因子
#define leg_length_p 0.01 /* 旧腿长比例系数，V35调腿规划不使用 */


// 方向的遥控器通道号码
#define CHASSIS_LENGTH_CHANNEL 3 /* 腿长遥控通道索引3，对应左摇杆腿长输入 */

// 方向的遥控器通道号码
#define CHASSIS_LENGTH_rl_CHANNEL 2 /* 旧左右腿差动通道索引2，V35未启用该调节路径 */

#define ta_kd  70 /* 旧关节目标控制阻尼参数，V35位置速度模式不使用 */
typedef struct
{
    const RC_ctrl_t *chassis_RC;         // 底盘使用的遥控器指针
    const fp32 *chassis_INS_angle;       // 获取欧拉角，0:yaw, 1:pitch, 2:roll 单位 rad
    const fp32 *chassis_gyro_data;       // 获取角速度，0:x轴, 1:y轴, 2:roll轴 单位 rad/s
		float MI_MotorTarget_angle[4];       //四个小米电机的目标位置
		float last_MI_MotorTarget_angle[4];  //四个小米电机上一次的目标位置
	  float Reality_angle[4];              //四个小米电机的处理后的现实角度
	  float Reality_left_angle,Reality_right_angle;      //左右腿根据反馈计算出的角度
	  float Target_left_angle,Target_right_angle;        //左右腿的目标角度
	  float Reality_left_length,Reality_right_length;    //左右腿根据反馈计算出的长度
	  float Target_left_length,Target_right_length;      //左右腿的目标长度
	  float Target_left_heigth,Target_right_heigth;      //左右目标高度
	  float Reality_left_heigth,Reality_right_heigth;   //左右实际高度
	  float car_angle;  //解算后车倾倒的角度
		float car_heigth; /* 旧车体高度变量，mm */
	  float DM_MotorTarget_angle[4];     //达妙电机目标位置 /* 四个达妙机构目标关节角rad，按电机1至4排列 */
}  leg_move_t;
extern void Leg_control_task(void const *pvParameters);
extern void Body_roll_task(void const *argument);

extern const float *get_CAR_angle(void);
extern float get_leg_balance_level_neutral_rad(void); /* 骞宠　鑵挎帶鎹曡幏鐨勬按骞冲弬鑰冿紝rad */
extern const float *get_Leg_length(void);
extern const MI_Motor* get_MI_Motor_address(void);
extern bool leg_control_ready(void);
extern bool leg_wheel_bench_ready(void);
extern void send_dm_motor_target(void);
#endif
