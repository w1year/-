#include "chassis_task.h"
#include "cmsis_os.h"
#include "INS_task.h"
#include <stdio.h> 
#include "main.h"
#include "usart.h"
#include "string.h"
#include <math.h> 
#include "CAN_receive.h"
#include "Leg_control_task.h"
#include "Kalman.h"
#include "dm_config.h"
#include "robot_fault_alarm.h"
#include "bsp_buzzer.h"

//底盘运动数据结构体
chassis_move_t chassis_move;
const RC_ctrl_t *local_rc_ctrl;
int ch0;
//uint8_t buffer[16];
const MI_Motor * motors;
float aaa[4];
int begin = 1;
double advance_v;
double turn_v;
int Turn_Integral = 0; 
int Speed_Encoder_Integral = 0;

//9025电机输出限制  根据协议输出2408
float limit_value(float value) {
    if(!isfinite(value))return 0.0f;
    if(value>CHASSIS_TORQUE_PROTOCOL_LIMIT)return CHASSIS_TORQUE_PROTOCOL_LIMIT;
    if(value<-CHASSIS_TORQUE_PROTOCOL_LIMIT)return -CHASSIS_TORQUE_PROTOCOL_LIMIT;
    return value;
}

int off_ground_t =0;

void calculate_car_angular_velocity(chassis_move_t *move) {
    uint32_t now=HAL_GetTick();
    float angle=*move->carangle;
    uint32_t elapsed=now-move->angle_sample_tick;
    if(!move->angle_rate_valid || !isfinite(angle) || !isfinite(move->lastcarangle) ||
       elapsed>CHASSIS_ANGLE_RATE_MAX_GAP_MS){
        move->caranglespeed=0.0f;
        move->angle_rate_valid=isfinite(angle);
    }else if(elapsed!=0U){
        /* Preserve the legacy negative-derivative sign and rad/s units. */
        float rate=(move->lastcarangle-angle)*1000.0f/(float)elapsed;
        move->caranglespeed=rate*0.8f+move->caranglespeed*0.2f;
    }else return;
    move->lastcarangle=angle;
    move->angle_sample_tick=now;
}

int rc_deadband_limit(int input, int output)
{
    // 如果输入值超过死区范围或小于负死区范围，则将输出值设置为输入值
    if (input > CHASSIS_RC_DEADLINE || input < -CHASSIS_RC_DEADLINE)
    {
        output = input;
    }
    else
    {
        // 否则将输出值设置为0
        output = 0;
    }
    return output;
}

//float balance_P = -76;
float balance_P = -150;
//float balance_D = 210;
float balance_D = 0;
//int balance1 = 0;
//float Bias = 0.0f;
void balance(chassis_move_t *move)
{
    calculate_car_angular_velocity(move);
    float bias=*move->carangle*57.295779513f-Mechanical_angle;
    float output=balance_P*bias+balance_D*move->caranglespeed;
    output=limit_value(output);
    move->givecurrent1=(int)output;
    move->givecurrent2=(int)output;
}

/* Passive diagnostics only: never send or enable from this function.
 * [0] body deg, [1] bias deg, [2] negative derivative rad/s,
 * [3] pitch gyro rad/s, [4/5] actual signed left/right protocol targets,
 * [6] roll deg. Zero targets and valid=0 for nonfinite input.
 */
volatile float balance_shadow[7];
volatile uint32_t balance_shadow_tick, balance_shadow_count;
volatile uint8_t balance_shadow_valid;
static void balance_shadow_tick_update(chassis_move_t *move)
{
    balance(move);
    float angle=*move->carangle;
    float gyro=move->chassis_gyro_data[1];
    float roll=move->chassis_INS_angle[2];
    balance_shadow_valid=isfinite(angle) && isfinite(gyro) && isfinite(roll);
    balance_shadow[0]=angle*57.295779513f;
    balance_shadow[1]=balance_shadow[0]-Mechanical_angle;
    balance_shadow[2]=move->caranglespeed;
    balance_shadow[3]=gyro;
    balance_shadow[4]=balance_shadow_valid ? limit_value(move->givecurrent1) : 0.0f;
    balance_shadow[5]=balance_shadow_valid ? limit_value(-move->givecurrent2) : 0.0f;
    balance_shadow[6]=roll*57.295779513f;
    balance_shadow_tick=HAL_GetTick();
    balance_shadow_count++;
}

float velocity_P = 1.5;
float velocity_I = 0.03;
void velocity(chassis_move_t *chassis_move_init)
{  
	
    static int  Speed_Velocity,Speed_Encoder_Filtered = 0 , Speed_Encoder_Error;
	   static float Speed_Movement = 0.0f; 
	  // 处理遥控器输入，确定设定速度大小
	  Speed_Movement =( advance_v* Speed_scaling_factor) * 0.25 + Speed_Movement *0.75;
	  
    // 获取编码器测量值，计算速度偏差
    /* Legacy speed_rpm field is raw degrees/second for 9025. */
    float Encoder_Left = WHEEL_LEFT_FEEDBACK_SIGN * chassis_move_init->motomeasure1->speed_rpm;
    float Encoder_Right = WHEEL_RIGHT_FEEDBACK_SIGN * chassis_move_init->motomeasure2->speed_rpm;
    // 计算平均速度偏差
//    Speed_Encoder_Error = (Encoder_Left + Encoder_Right) / 2.0f - Speed_Movement;
		// 目标速度 - 实际速度
		Speed_Encoder_Error = Speed_Movement - (Encoder_Left + Encoder_Right) / 2.0f;

    // 一阶低通滤波器
    Speed_Encoder_Filtered = Speed_Encoder_Filtered * 0.8f + Speed_Encoder_Error * 0.2f;

    // 积分累加，用于积分控制
    Speed_Encoder_Integral  += (Speed_Encoder_Filtered*1.4);
     

		// 限制积分在范围内
    if (Speed_Encoder_Integral > Speed_Integral_Limitation) {
        Speed_Encoder_Integral = Speed_Integral_Limitation;
    } else if (Speed_Encoder_Integral < -Speed_Integral_Limitation) {
        Speed_Encoder_Integral = -Speed_Integral_Limitation;
    }
		// 应用PI控制计算最终速度
//    Speed_Velocity = Speed_Encoder_Filtered * velocity_KP + Speed_Encoder_Integral * velocity_KI;
		Speed_Velocity = Speed_Encoder_Filtered * velocity_P + Speed_Encoder_Integral * velocity_I;
		
		if (Speed_Velocity > Speed_Outout_Limitation) {
        Speed_Velocity = Speed_Outout_Limitation;
    } else if (Speed_Velocity < -Speed_Outout_Limitation) {
        Speed_Velocity = -Speed_Outout_Limitation;
    }
		
	 chassis_move_init->givecurrent1 += Speed_Velocity;
	 chassis_move_init->givecurrent2 += Speed_Velocity;
						 
}


float turn_P = 3;
float turn_D = 0.3;
void Turn(chassis_move_t *chassis_move_init)
{  
		float turn_I = turn_P / 200;
    static int Turn_Velocity,last_data ,Turn_Filtered = 0, Turn_Error;
    int Turn_Movement = 0; 
	  // 处理遥控器输入，确定设定速度大小
		Turn_Movement = rc_deadband_limit(chassis_move_init->chassis_RC->rc.ch[CHASSIS_TURN_CHANNEL], Turn_Movement);	  
		
   	//与缩放因子相乘，保证大小合理
	  Turn_Movement = Turn_Movement * Directional_scaling_factor;
	
    // 计算角速度偏差
    Turn_Error = chassis_move_init->chassis_gyro_data[2] * 57.2957f - Turn_Movement;

    // 一阶低通滤波器
    Turn_Filtered = Turn_Filtered * 0.8f + Turn_Error * 0.2f;
    // 积累误差用于积分项
    Turn_Integral += (Turn_Filtered*8.5);

		// 限制积分在范围内
    if (Turn_Integral > Turn_Integral_Limitation) {
        Turn_Integral = Turn_Integral_Limitation;
    } else if (Turn_Integral < -Turn_Integral_Limitation) {
        Turn_Integral = -Turn_Integral_Limitation;
    }
	
    // 应用PI控制计算最终速度
//    Turn_Velocity = Turn_Filtered * turn_Kp + Turn_Integral * turn_KI  + (last_data -chassis_move_init->chassis_gyro_data[2]) * 90;
//		Turn_Velocity = Turn_Filtered * turn_P + Turn_Integral * turn_I  + (last_data -chassis_move_init->chassis_gyro_data[2]) * 90;
		Turn_Velocity = Turn_Filtered * turn_P + Turn_Integral * turn_I  + (last_data -chassis_move_init->chassis_gyro_data[2]) * 90 + chassis_move_init->chassis_INS_angle[2] * turn_D;
    if (Turn_Velocity > Turn_Outout_Limitation) {
        Turn_Velocity = Turn_Outout_Limitation;
    } else if (Turn_Velocity < -Turn_Outout_Limitation) {
        Turn_Velocity = -Turn_Outout_Limitation;
    }		
		
		last_data = chassis_move_init->chassis_gyro_data[2];
		
    chassis_move_init->givecurrent1 += Turn_Velocity;
    chassis_move_init->givecurrent2 -= Turn_Velocity;
		
				
}

static void chassis_init(chassis_move_t *chassis_move_init)
{   
	  //初始化两个驱动电机
		send_9025motor_off_command(1);
		send_9025motor_off_command(3);
		vTaskDelay(3000);

	  // 获取遥控器指针
    chassis_move_init->chassis_RC = get_remote_control_point();
		//获取小车解算完的角度
		chassis_move_init->carangle = get_CAR_angle(); 
		
		chassis_move_init->carlength = get_Leg_length();
	
	  motors = get_MI_Motor_address();  // 获取数组地址
    // 获取陀螺仪姿态角指针
    chassis_move_init->chassis_INS_angle = get_INS_angle_point();
    // 获取陀螺仪角速度数据指针
    chassis_move_init->chassis_gyro_data = get_gyro_data_point();

    // 获取底盘电机测量数据指针（电机1）
    chassis_move_init->motomeasure1 = get_chassis_motor_measure_point(0);

    // 获取底盘电机测量数据指针（电机2）
    chassis_move_init->motomeasure2 = get_chassis_motor_measure_point(1);
	
}


//防手贱
void Swing_avoidance(chassis_move_t *chassis_move_init){
		static int this_v,last_v,v_time = 0;
		this_v =  rc_deadband_limit(chassis_move_init->chassis_RC->rc.ch[CHASSIS_SPEED_CHANNEL], this_v);
		if(this_v == 0 && last_v!=0){
					v_time = 20;
		}
		advance_v = this_v;
		
		if((this_v - last_v) > 60){
			advance_v = last_v + 60; 
			last_v = advance_v;
		}
		
		if((this_v - last_v) <- 60){
			advance_v = last_v - 60; 
			last_v = advance_v;
		}
		
		if(v_time >0){
			advance_v = 0;
			v_time--;
			last_v = this_v;
		}
		
}
#if BASIC_PRO_MODE
#if BASIC_A2_MODE
#include "basic_a2_controller.h"
#else
volatile robot_fault_t robot_fault_code;
volatile robot_fault_t robot_last_fault_code;

void robot_fault_raise(robot_fault_t code)
{
    if (code==ROBOT_FAULT_NONE) return;
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    if (robot_fault_code==ROBOT_FAULT_NONE) {
        robot_fault_code=code;
        robot_last_fault_code=code;
    }
    __set_PRIMASK(irq);
}

void robot_fault_acknowledge(void)
{
    robot_fault_code=ROBOT_FAULT_NONE;
}

static void robot_fault_buzzer_tick(void)
{
    static robot_fault_beep_t beep;
    robot_fault_t code=robot_fault_code;
    buzzer_fault_control(code!=ROBOT_FAULT_NONE,
                         robot_fault_beep_update(&beep,code,HAL_GetTick()));
}

#include "basic_pro_controller.h"
#endif
#endif
void chassis_task(void const *pvParameters)
{
    bool wheels_enabled = false;
    bool balance_fault = false;
    (void)pvParameters;
    vTaskDelay(CHASSIS_TASK_INIT_TIME);
    remote_control_init();
    chassis_init(&chassis_move);
    local_rc_ctrl = get_remote_control_point();
#if BASIC_PRO_MODE
    TickType_t basic_wake=xTaskGetTickCount();
    for (;;) {
        basic_pro_tick(&chassis_move);
#if !BASIC_A2_MODE
        robot_fault_buzzer_tick();
#endif
        vTaskDelayUntil(&basic_wake,pdMS_TO_TICKS(CHASSIS_CONTROL_TIME_MS));
    }
#endif
    for (;;) {
        if (WHEEL_FEEDBACK_ONLY) {
#if BALANCE_SHADOW_TEST
            balance_shadow_tick_update(&chassis_move);
#endif
            wheel_feedback_monitor_tick();
            wheels_enabled = false;
            vTaskDelay(pdMS_TO_TICKS(CHASSIS_CONTROL_TIME_MS));
            continue;
        }
        if (DM_HOLD_TEST || DM_FEEDBACK_ONLY) {
            /* Bench tests require wheel power off. chassis_init disables them;
             * do not mix repeated wheel traffic into the DM diagnostic bus.
             */
            wheels_enabled = false;
            vTaskDelay(pdMS_TO_TICKS(CHASSIS_CONTROL_TIME_MS));
            continue;
        }
        if(remote_control_is_online() && chassis_move.chassis_RC->rc.s[1]==1U)balance_fault=false;
        float balance_bias=*chassis_move.carangle-Mechanical_angle/57.295779513f;
        bool balance_ready=leg_control_ready() && wheel_control_feedback_ready() &&
            isfinite(balance_bias) && fabsf(balance_bias)<=CHASSIS_BALANCE_MAX_TILT_RAD;
        if (!balance_ready || balance_fault) {
            if(wheels_enabled)balance_fault=true;
            if (wheels_enabled) {
                send_9025torque_control_command(1, 0);
                vTaskDelay(1);
                send_9025torque_control_command(3, 0);
                vTaskDelay(1);
            }
            /* Retry disable while stopped, including after a dropped TX frame. */
            send_9025motor_off_command(1);
            vTaskDelay(1);
            send_9025motor_off_command(3);
            wheels_enabled = false;
            Turn_Integral = 0;
            Speed_Encoder_Integral = 0;
            chassis_move.angle_rate_valid=0;
            vTaskDelay(pdMS_TO_TICKS(CHASSIS_CONTROL_TIME_MS));
            continue;
        }
        if (!wheels_enabled) {
            bool left_ok=send_9025torque_control_command(1,0);
            bool right_ok=send_9025torque_control_command(3,0);
            if(left_ok && right_ok){
                left_ok=send_9025motor_enable_command(1);
                vTaskDelay(1);
                right_ok=send_9025motor_enable_command(3);
            }
            if(!left_ok || !right_ok){
                send_9025motor_off_command(1);send_9025motor_off_command(3);
                balance_fault=true;wheels_enabled=false;
                vTaskDelay(pdMS_TO_TICKS(CHASSIS_CONTROL_TIME_MS));continue;
            }
            vTaskDelay(1);
            chassis_move.lastcarangle = *chassis_move.carangle;
            chassis_move.caranglespeed = 0;
            chassis_move.angle_rate_valid=0;
            begin = 1;
            wheels_enabled = true;
        }
        Swing_avoidance(&chassis_move);
        balance(&chassis_move);
        /* Enable individually only after vehicle tuning:
         * velocity(&chassis_move);
         * Turn(&chassis_move);
         */
        if (leg_control_ready() && wheel_control_feedback_ready()) {
            bool left_ok=send_9025torque_control_command(1, limit_value(chassis_move.givecurrent1));
            vTaskDelay(1);
            bool right_ok=send_9025torque_control_command(3, limit_value(-chassis_move.givecurrent2));
            if(!left_ok || !right_ok){
                send_9025motor_off_command(1);send_9025motor_off_command(3);
                balance_fault=true;wheels_enabled=false;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(CHASSIS_CONTROL_TIME_MS));
    }
}
