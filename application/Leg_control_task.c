#include "cmsis_os.h"
#include "main.h"
#include "Leg_control_task.h"
#include "cmsis_os.h"
#include "INS_task.h"
#include <stdio.h> 
#include "main.h"
#include "usart.h"
#include "string.h"
#include "arm_math.h"
#include <stdbool.h>
#include <math.h>
#include "dm_motor.h"
#include "detect_task.h"
#include "CAN_receive.h"
#include "robot_fault_alarm.h"
#if DM_LEG_TEACH_ONLY || BASIC_LEG_HEIGHT_CONTROL
#include "leg_height_control.h"
#include "body_level_monitor.h"
#include "body_roll_control.h"
#endif
#if BASIC_LEG_HEIGHT_CONTROL
extern volatile uint32_t INS_sample_tick, INS_sample_count;
extern volatile uint8_t INS_calibration_state;
static volatile body_roll_sample_t body_roll_latest;
volatile uint32_t body_roll_sample_count; /* 独立任务循环次数，含待校准及停车阶段 */

void Body_roll_task(void const *argument)
{
    (void)argument;
    const float *angles=get_INS_angle_point();
    TickType_t wake=xTaskGetTickCount();
    for (;;) {
        body_roll_sample_t sample;
        float roll;
        uint32_t imu_tick,imu_count;
        uint8_t calibration;
        taskENTER_CRITICAL();
        sample.tick=HAL_GetTick();
        roll=angles[2];
        imu_tick=INS_sample_tick;
        imu_count=INS_sample_count;
        calibration=INS_calibration_state;
        taskEXIT_CRITICAL();
        sample.valid=calibration==2U && imu_count!=0U &&
                     (uint32_t)(sample.tick-imu_tick)<=BODY_ROLL_IMU_TIMEOUT_MS && isfinite(roll);
        sample.error_deg=sample.valid ? (roll-BODY_LEVEL_ROLL_ZERO_RAD)*57.295779513f : 0.0f;
        sample.rate_mm_s=sample.valid ? body_roll_requested_rate(sample.error_deg) : 0.0f;
        taskENTER_CRITICAL();
        body_roll_latest=sample;
        ++body_roll_sample_count;
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(BODY_ROLL_PERIOD_MS));
    }
}
#endif
#if BASIC_LEG_HEIGHT_CONTROL
static bool leg_balance_geometry_ready; /* V35有符号几何坐标基准是否建立 */
static float leg_balance_geometry_bias; /* 新旧虚拟腿角坐标的对齐偏置，rad */
static volatile float leg_balance_level_neutral_rad; /* 本次捕获腿姿下，平台水平对应的虚拟腿角，rad */

float get_leg_balance_level_neutral_rad(void)
{
    return leg_balance_level_neutral_rad;
}
extern volatile uint8_t basic_pro_state;
extern volatile uint32_t basic_pro_start_phase,basic_pro_control_ready;
extern volatile float basic_pro_diag[16];
extern volatile float basic_pro_cascade_diag[6];
extern volatile float basic_pro_level_motion[3];
#endif
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

//定义四个小米电机结构体
MI_Motor XMI_MOTOR[4];
//定义四个达妙电机结构体
static volatile float joint_feedback[4]; /* 四电机经零偏和方向换算的机构关节角，rad */
static volatile bool leg_geometry_valid; /* 最近一次腿部几何求解是否有效 */
static volatile uint32_t leg_geometry_tick; /* 腿部几何最近更新时间，ms */
volatile uint32_t leg_bench_not_ready_mask; /* 腿部未就绪原因位图，供底盘启动和故障判断 */
volatile uint8_t basic_pro_leg_stop_request; /* 轮控停止后要求腿控同步停止的标志 */
static volatile bool leg_running; /* 腿电机是否处于运行控制状态 */
static bool leg_send_ok; /* 本轮腿电机CAN指令是否全部发送成功 */
static float requested_height_mm = 0.0f; /* 旧完整腿控请求高度，mm；V35使用独立调腿进度 */
double jioasu;
//四个电机的极性
int XMI_MOTOR_Polarity[] = {-1, 1, 1, -1};//初始化时的极性 /* 旧小米电机极性，V35达妙方向由dm_joint_config决定 */
int XMI_Polarity[] = {-1,1,1,-1};//设置完零点后的极性 /* 旧小米零点后极性，V35达妙路径不使用 */
uint8_t buffer[16];
int i_number=0; // 循环用
double aasdada;
double jiaosudu;
double jioa;
// 定义连杆长度的常量
double l1 = DM_UPPER_LINK_MM; /* 上连杆长度，电机轴至膝，mm */
double l2 = DM_LOWER_LINK_MM; /* 下连杆长度，膝至轮轴，mm */
double l0 = DM_BASE_DISTANCE_MM / 2.0; /* 同侧两电机半轴距，mm */

//调试用变量 右腿
float aange;
float jiao1;
float jiao2;
float jd;
const motor_measure_t *motomeasure[2];
double caraa = 0;
//腿部信息机构体
leg_move_t leg_move;

//遥控器死区限制
int leg_rc_deadband_limit(int input, int output)
{
    // 如果输入值超过死区范围或小于负死区范围，则将输出值设置为输入值
    if (input > leg_CHASSIS_RC_DEADLINE || input < -leg_CHASSIS_RC_DEADLINE)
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

//角度输出限制
void limit_angle(void) {
    for (unsigned i = 0; i < 4; ++i) {
        float *q = &leg_move.DM_MotorTarget_angle[i];
        if (*q < dm_joint_config[i].minimum) *q = dm_joint_config[i].minimum;
        if (*q > dm_joint_config[i].maximum) *q = dm_joint_config[i].maximum;
    }
}

//目标长度限制函数
void limit_leg_length(void) {
    if (leg_move.Target_right_heigth < DM_HEIGHT_MIN_MM) leg_move.Target_right_heigth = DM_HEIGHT_MIN_MM;
    if (leg_move.Target_right_heigth > DM_HEIGHT_MAX_MM) leg_move.Target_right_heigth = DM_HEIGHT_MAX_MM;
    if (leg_move.Target_left_heigth < DM_HEIGHT_MIN_MM) leg_move.Target_left_heigth = DM_HEIGHT_MIN_MM;
    if (leg_move.Target_left_heigth > DM_HEIGHT_MAX_MM) leg_move.Target_left_heigth = DM_HEIGHT_MAX_MM;
}


//发送小米电机数据
void send_xiaomi_motor_target(){
	limit_angle();
	for(i_number=0;i_number<=3;i_number++){	
			set_Limit_speed_cybergear(&XMI_MOTOR[i_number],MI_max_xpeed);
			set_position_cybergear(&XMI_MOTOR[i_number], XMI_Polarity[i_number] * leg_move.MI_MotorTarget_angle[i_number]);
		   vTaskDelay(3);
		}

}

// 辅助计算单侧腿部的位置函数
void compute_leg(double motor_angle1, double motor_angle2, double *angle, double *length,double*heigth) {
    double phi1 = 3.490658503988659 - fabs(motor_angle1); // 计算第一个角度
    double phi4 = fabs(motor_angle2) - 0.3490658503988659; // 计算第四个角度

    double s1 = sin(phi1); // 第一个角的正弦值
    double s4 = sin(phi4); // 第四个角的正弦值
    double c1 = cos(phi1); // 第一个角的余弦值
    double c4 = cos(phi4); // 第四个角的余弦值

    double a0 = 2 * l2 * (2 * l0 + l1 * (c4 - c1)); // 计算公式中的 a0
    double b0 = 2 * l2 * l1 * (s4 - s1); // 计算公式中的 b0
    double c0 = (a0 * a0 + b0 * b0) / (4 * l2 * l2); // 计算公式中的 c0

    double discriminant = a0*a0 + b0*b0 - c0*c0;
    if (!isfinite(discriminant) || discriminant < 0.0) {
        *angle = *length = *heigth = NAN; return;
    }
    double phi2 = 2 * atan2((b0 + sqrt(discriminant)), (a0 + c0)); // 计算第二个角度
    double xc = l1 * c1 + l2 * cos(phi2); // x 坐标计算
    double yc = l1 * s1 + l2 * sin(phi2); // y 坐标计算

    double L = sqrt((xc - l0) * (xc - l0) + yc * yc); // 计算连杆长度
    if (!isfinite(L) || L < 1e-6) { *angle = *length = *heigth = NAN; return; }
    double ratio = (xc - l0) / L;
    if (ratio > 1.0) ratio = 1.0;
    if (ratio < -1.0) ratio = -1.0;
    double phi0 = acos(ratio); // 计算连杆与x轴的角度
     
		//L为腿的长度
		//lengt为推向对于地面的高度
		*angle = phi0; // 返回计算的角度
		*heigth = L * sin(phi0);// 返回高度
    *length = L; // 返回腿长度
}

// 腿部姿态解算
void compute_leg_position(void) {
    double la, ll, lh, ra, rl, rh;
    float q[4];
    for (unsigned i = 0; i < 4; ++i) {
        dm_feedback_t fb;
        if (!dm_feedback_read(i, &fb)) { leg_geometry_valid=false; return; }
        q[i] = dm_joint_position(i, fb.position);
    }
    compute_leg(q[0], q[1], &la, &ll, &lh);
    compute_leg(q[3], q[2], &ra, &rl, &rh);
    if (!isfinite(la) || !isfinite(ll) || !isfinite(lh) ||
        !isfinite(ra) || !isfinite(rl) || !isfinite(rh)) { leg_geometry_valid=false; return; }
#if BASIC_LEG_HEIGHT_CONTROL
    if(leg_balance_geometry_ready){
        float lx,lh_signed,rx,rh_signed;
        if(!leg_signed_pose(q[0],q[1],&lx,&lh_signed)||!leg_signed_pose(q[3],q[2],&rx,&rh_signed)){leg_geometry_valid=false;return;}
        la=atan2f(lh_signed,lx)+leg_balance_geometry_bias;
        ra=atan2f(rh_signed,rx)+leg_balance_geometry_bias;
        ll=hypotf(lx,lh_signed);rl=hypotf(rx,rh_signed);lh=lh_signed;rh=rh_signed;
    }
#endif
    float body_angle=(la+ra)/2.0+leg_move.chassis_INS_angle[1]-M_PI/2;
    float body_height=(lh+rh)/2.0;
    if(!isfinite(body_angle) || !isfinite(body_height)){leg_geometry_valid=false;return;}
    /* Publish only a completed result. Expensive kinematics never runs with IRQs masked. */
    uint32_t irq=__get_PRIMASK();__disable_irq();
    for(unsigned i=0;i<4;i++)joint_feedback[i]=q[i];
    leg_move.Reality_left_angle=la;leg_move.Reality_left_length=ll;leg_move.Reality_left_heigth=lh;
    leg_move.Reality_right_angle=ra;leg_move.Reality_right_length=rl;leg_move.Reality_right_heigth=rh;
    leg_move.car_angle=body_angle;leg_move.car_heigth=body_height;
    leg_geometry_tick=HAL_GetTick();leg_geometry_valid=true;
    __set_PRIMASK(irq);
}
    float tarangle = 0.0; // 目标角度
//横滚角控制


float roll_pid_p = 230; /* 旧横滚腿高补偿P参数，V35调腿路径不使用该PID */
float roll_pid_i = 0; /* 旧横滚腿高补偿I参数，V35调腿路径不使用该PID */
float roll_pid_d = 145; /* 旧横滚腿高补偿D参数，V35调腿路径不使用该PID */
float previous_rolla_err = 0.0;
float integral_rolla_err = 0.0;
float rolla_err;
void roll_pid(){
//    static float roll_pid_p = 230; // 比例系数 /* 旧横滚腿高补偿P参数，V35调腿路径不使用该PID */
//    static float roll_pid_i = 0;    // 积分系数，需要根据实际情况调整 /* 旧横滚腿高补偿I参数，V35调腿路径不使用该PID */
//    static float roll_pid_d = 0; // 微分系数 /* 旧横滚腿高补偿D参数，V35调腿路径不使用该PID */
//    static float previous_rolla_err = 0.0; // 记录上一次误差
//    static float integral_rolla_err = 0.0; // 累积误差
    tarangle = 0.0; // 目标角度
//    float rolla_err; // 当前误差
    float rolla_diff; // 变化率
    float output; 	
    rolla_err = leg_move.chassis_INS_angle[2] - tarangle; // 计算当前误差
    rolla_diff = rolla_err - previous_rolla_err; // 计算误差变化率
    integral_rolla_err += rolla_err*1.5; // 更新积分累积误差

    // Bench verified: INS_angle[2] roll rate is INS_gyro[0] (rad/s).
    output = roll_pid_p * rolla_err + roll_pid_i * integral_rolla_err + roll_pid_d * leg_move.chassis_gyro_data[0];//* rolla_diff; // 计算PID输出
		//aasdada = output = ((441*tan(leg_move.chassis_INS_angle[2]))/2) + leg_move.chassis_gyro_data[1] * 5;

    leg_move.Target_right_heigth = leg_move.Target_right_heigth - output/2;
    leg_move.Target_left_heigth = leg_move.Target_left_heigth + output/2 + 5;
}


//腿部长度控制
void leg_length_control(void) {
    float height = requested_height_mm;
    int rc = leg_move.chassis_RC->rc.ch[CHASSIS_LENGTH_CHANNEL];
    if (rc > leg_CHASSIS_RC_DEADLINE || rc < -leg_CHASSIS_RC_DEADLINE)
        height += rc * DM_HEIGHT_RATE_MM_S_PER_RC * (DM_CONTROL_PERIOD_MS / 1000.0f);
    if (height < DM_HEIGHT_MIN_MM) height = DM_HEIGHT_MIN_MM;
    if (height > DM_HEIGHT_MAX_MM) height = DM_HEIGHT_MAX_MM;
    requested_height_mm = height;
    leg_move.Target_left_heigth = leg_move.Target_right_heigth = height;
    roll_pid();
    limit_leg_length();
}



//输出角度计算
void CalculateLegParameters(bool isRightLeg) {
    float target_length = isRightLeg ? leg_move.Target_right_heigth : leg_move.Target_left_heigth;
    float target_angle = isRightLeg ? leg_move.Target_right_angle : leg_move.Target_left_angle;
    if (!isfinite(target_angle) || fabs(sin(target_angle)) < 1e-5 ||
        fabs(tan(target_angle)) < 1e-5) { leg_geometry_valid = false; return; }
    float l0p = target_length / tan(target_angle);
    float lp = target_length / sin(target_angle);
    float leb = sqrt(pow(lp, 2) + pow(l0, 2) - 2 * lp * l0 * cos(target_angle));
    float jiaoeba = acos((pow(leb, 2) + pow(l0, 2) - pow(lp, 2)) / (2 * leb * l0));
    float jiaoebc = acos((pow(l1, 2) + pow(leb, 2) - pow(l2, 2)) / (2 * leb * l1));
    float lea = sqrt(pow(target_length, 2) + pow((l0 + l0p), 2));
    float jiaoeab = acos((pow(lea, 2) + pow(2 * l0, 2) - pow(leb, 2)) / (4 * lea * l0));
    float jiaoead = acos((pow(lea, 2) + pow(l1, 2) - pow(l2, 2)) / (2 * lea * l1));

    unsigned a = isRightLeg ? 2U : 1U;
    unsigned b = isRightLeg ? 3U : 0U;
    float qa = 3.49066f - (jiaoeba + jiaoebc);
    float qb = 3.49066f - (jiaoeab + jiaoead);
    if (!isfinite(qa) || !isfinite(qb)) { leg_geometry_valid = false; return; }
    leg_move.DM_MotorTarget_angle[a] = qa;
    leg_move.DM_MotorTarget_angle[b] = qb;
}

void Target_angle_calculation() {
		caraa = caraa *0.7 + leg_move.chassis_INS_angle[1] *0.3;
    // Bench verified: INS_angle[1] pitch rate is INS_gyro[1] (rad/s).
    double speed_kd = -0.1;
  	// 右腿角度计算
    leg_move.Target_left_angle = leg_move.Target_right_angle = ((leg_move.Reality_right_angle + leg_move.Reality_left_angle )/2+ caraa +leg_move.chassis_gyro_data[1]*speed_kd);
		
		
		//根据高度计算 角度限制值
	  float xian_right = leg_move.Target_left_heigth * 0.0154 + 1.5;
    float xian_left = leg_move.Target_right_heigth * 0.0154 + 1.5;
		if(xian_right>12)xian_right =12;
		if(xian_left>12)xian_left =12;
	
		//限制角度
    // 左腿角度计算
    if (leg_move.Target_left_angle > xian_left) {
        leg_move.Target_left_angle = xian_left;
    } else if (leg_move.Target_left_angle < -xian_left) {
        leg_move.Target_left_angle = -xian_left;
    }
	
	  if (leg_move.Target_right_angle > xian_right) {
        leg_move.Target_right_angle = xian_right;
    } else if (leg_move.Target_right_angle < -xian_right) {
        leg_move.Target_right_angle = -xian_right;
    }
	
		// 计算期望腿长度
//		leg_move.Target_left_length = leg_move.Target_left_heigth / sin(leg_move.Target_left_angle);//////////////////
//		leg_move.Target_right_length = leg_move.Target_right_heigth / sin(leg_move.Target_right_angle);
//	
    CalculateLegParameters(true); // 为右腿调用计算函数

    CalculateLegParameters(false); // 为左腿调用计算函数
}

// 获取当前系统运行时间，单位为毫秒
uint32_t getRunTimeMillis() {
    TickType_t ticks = xTaskGetTickCount();
    uint32_t millis = ticks * portTICK_PERIOD_MS;
    return millis;
}

//对输出的角度进行pid 的kd 保证输出的变化率不会太大
void Target_angle_pid(){
    double alpha = 0.3;  // 低通滤波系数，可以根据需要调整以优化响应时间和平滑度
    double changeing = 0;
    double this_target_angle = 0;
	  double kdd = 0;
		kdd =  -0.1739 *leg_move.car_heigth + 80;

    for(i_number=0; i_number<=3; i_number++){
        changeing = leg_move.MI_MotorTarget_angle[i_number] - leg_move.last_MI_MotorTarget_angle[i_number];
        leg_move.MI_MotorTarget_angle[i_number] = leg_move.MI_MotorTarget_angle[i_number] + changeing * kdd;		
				leg_move.last_MI_MotorTarget_angle[i_number] = leg_move.MI_MotorTarget_angle[i_number] ;
		}	
}

//Mi_int 小米电机初始化函数
void Mi_int(void) {
    /* No homing or fixed-position motion at boot. */
    leg_running = false;
}







//提供车体计算后的角度数据
const float *get_CAR_angle(void)
{
    return &(leg_move.car_angle); // 返回指向 car_angle 的指针
}

//提供计算后的车体长度数据
const float *get_Leg_length(void)
{		
    return &(leg_move.car_heigth); // 返回指向 car_angle 的指针
}

// 提供小米电机shuj数组
const MI_Motor* get_MI_Motor_address(void) {
    return XMI_MOTOR;  // 返回数组的地址
}

//腿部任务初始化
void leg_controlint(){
		leg_move.chassis_RC = get_remote_control_point();
		leg_move.chassis_gyro_data = get_gyro_data_point();
		leg_move.chassis_INS_angle = get_INS_angle_point();
		motomeasure[0] = get_chassis_motor_measure_point(0);
		motomeasure[1] = get_chassis_motor_measure_point(1);
		Mi_int();
		for(int nn=0;nn<=200;nn++){
		compute_leg_position();//腿部姿态解算
			vTaskDelay(1);	
		}	
		
}
int lasts0 = 1;
int n = 0;
int sada=0;
static bool leg_switch_run(void) {
    uint8_t sw = leg_move.chassis_RC->rc.s[1];
    return (sw == 2U || sw == 3U) && !toe_is_error(DBUS_TOE);
}

bool leg_control_ready(void) {
    return !DM_FEEDBACK_ONLY && !DM_HOLD_TEST && DM_CALIBRATION_CONFIRMED && leg_running && leg_geometry_valid &&
        remote_control_is_online() && leg_switch_run() && dm_feedback_ready(true);
}

static void stop_dm_all(void) {
    leg_running = false;
    for (unsigned i = 0; i < 4; ++i) dm_special(i, 0xFD);
}

/* Dedicated hold-test state, readable through the matching AXF.
 * state: 0=disarmed, 1=armed/waiting, 2=holding, 3=latched stop.
 * reason: 0=none, 1=remote, 2=position, 3=feedback, 4=time, 5=TX.
 */
extern volatile uint8_t wheel_test_state;
volatile float dm_joint_hold_peak_error[4]; /* 四关节本轮最大目标跟随误差，rad */
volatile uint8_t dm_hold_state, dm_hold_reason; /* 腿部状态0空闲1准备2持位3停止；停止原因记录在reason */
volatile uint8_t dm_hold_last_exit_reason; /* 最近一次退出原因，保留至下次退出供排查 */
volatile uint32_t dm_hold_exit_tick, dm_hold_exit_elapsed; /* 退出时刻及本轮运行时长，ms */
volatile uint8_t dm_hold_exit_missing_mask, dm_hold_exit_disabled_mask; /* 退出时反馈缺失及电机失能位图，位0至3对应电机1至4 */
volatile dm_feedback_t dm_hold_exit_feedback[4]; /* 退出时四个电机反馈快照 */
static bool hold_armed, hold_active, hold_fault; /* 是否已准备、是否正在持位、是否故障锁定 */
static float hold_target[4]; /* 当前四关节持位目标rad，V35调腿时同步更新 */
static uint32_t hold_started, hold_last_poll; /* 持位开始及最近监测轮询时刻，ms */
static unsigned hold_poll_motor; /* 当前轮询腿电机数组索引0至3 */
#if BASIC_LEG_HEIGHT_CONTROL
static volatile bool hold_manual_recent;
static volatile uint32_t hold_manual_advance_tick;

static bool hold_manual_target_pending(uint32_t now)
{
    return hold_manual_recent && (uint32_t)(now-hold_manual_advance_tick)<DM_HOLD_MANUAL_CATCHUP_MS;
}
#endif

static float hold_position_error_limit(uint32_t now)
{
#if BASIC_LEG_HEIGHT_CONTROL
    if (hold_manual_target_pending(now)) return DM_HOLD_MANUAL_MAX_ERROR_RAD;
#else
    (void)now;
#endif
    return DM_HOLD_MAX_ERROR_RAD;
}

static float height_start_q[4], height_base_ik[4]; /* 旧定时收腿试验起点角及起点逆解角rad，V35不启用 */
static bool height_test_consumed; /* One attempt per MCU reset. */ /* 旧定时试验每次复位只允许一次，V35连续调腿不受此限制 */
static float height_base_left, height_base_right, height_angle_left, height_angle_right; /* 旧定时试验左右起点高度mm及虚拟腿角rad，V35不启用 */
volatile float dm_height_offset_mm; /* 旧定时试验当前高度增量mm，V35看dm_leg_teach_diag */
volatile float dm_height_peak_offset_mm, dm_height_peak_left_mm, dm_height_peak_right_mm; /* 旧定时试验目标及左右实测最大高度增量mm */
volatile float dm_height_min_offset_mm, dm_height_min_left_mm, dm_height_min_right_mm; /* 旧定时试验目标及左右实测最小高度增量mm */
volatile uint8_t dm_height_phase; /* 旧定时收腿试验阶段标志，V35不启用 */
volatile float dm_hold_exit_target[4]; /* 退出时四关节目标角快照，rad */

static bool height_test_targets(float delta, float out[4])
{
    if (!isfinite(delta) || delta > 0.0f || delta < -20.0f) return false;
    leg_move.Target_left_heigth = height_base_left + delta;
    leg_move.Target_right_heigth = height_base_right + delta;
    leg_move.Target_left_angle = height_angle_left;
    leg_move.Target_right_angle = height_angle_right;
    leg_geometry_valid = true;
    CalculateLegParameters(false);
    CalculateLegParameters(true);
    if (!leg_geometry_valid) return false;
    for (unsigned i = 0; i < 4U; ++i) {
        out[i] = leg_move.DM_MotorTarget_angle[i];
        if (!isfinite(out[i])) return false;
    }
    return true;
}

static bool height_test_prepare(void)
{
    float endpoint[4];
    if (height_test_consumed) return false;
    if (!(DM_HEIGHT_TEST_DELTA_MM < 0.0f && DM_HEIGHT_TEST_DELTA_MM >= -20.0f)) return false;
    compute_leg_position();
    if (!leg_geometry_valid) return false;
    height_base_left = leg_move.Reality_left_heigth;
    height_base_right = leg_move.Reality_right_heigth;
    height_angle_left = leg_move.Reality_left_angle;
    height_angle_right = leg_move.Reality_right_angle;
    if (height_base_left < 250.0f || height_base_left > 325.0f ||
        height_base_right < 250.0f || height_base_right > 325.0f ||
        fabsf(height_base_left-height_base_right) > 5.0f ||
        fabsf(height_angle_left-(float)(M_PI/2)) > 0.15f ||
        fabsf(height_angle_right-(float)(M_PI/2)) > 0.15f) return false;
    if (!height_test_targets(0, height_base_ik) ||
        !height_test_targets(DM_HEIGHT_TEST_DELTA_MM, endpoint)) return false;
    for (unsigned i = 0; i < 4U; ++i) {
        height_start_q[i] = hold_target[i];
        float q = height_start_q[i] + endpoint[i] - height_base_ik[i];
        if (fabsf(height_base_ik[i]-height_start_q[i]) > 0.005f ||
            fabsf(q-height_start_q[i]) > DM_HEIGHT_TEST_MAX_JOINT_DELTA_RAD ||
            q < dm_joint_config[i].minimum || q > dm_joint_config[i].maximum) return false;
    }
    dm_height_offset_mm = 0;
    dm_height_peak_offset_mm = dm_height_peak_left_mm = dm_height_peak_right_mm = 0;
    dm_height_min_offset_mm = dm_height_min_left_mm = dm_height_min_right_mm = 0;
    dm_height_phase = 1;
    return true;
}

static bool height_test_update(uint32_t elapsed)
{
    float delta, ik[4];
    if (elapsed < 1000U) { delta=0; dm_height_phase=1; }
    else if (elapsed < 1000U+DM_HEIGHT_RAMP_MS) {
        delta=DM_HEIGHT_TEST_DELTA_MM*(elapsed-1000U)/(float)DM_HEIGHT_RAMP_MS; dm_height_phase=2;
    } else { delta=DM_HEIGHT_TEST_DELTA_MM; dm_height_phase=3; }
    if (!height_test_targets(delta, ik)) return false;
    for (unsigned i=0; i<4U; ++i) {
        float q=height_start_q[i]+ik[i]-height_base_ik[i];
        if (!isfinite(q) || fabsf(q-height_start_q[i]) > DM_HEIGHT_TEST_MAX_JOINT_DELTA_RAD ||
            q < dm_joint_config[i].minimum || q > dm_joint_config[i].maximum) return false;
        hold_target[i]=q;
    }
    dm_height_offset_mm=delta;
    if (delta < dm_height_min_offset_mm) dm_height_min_offset_mm=delta;
    if (delta > dm_height_peak_offset_mm) dm_height_peak_offset_mm=delta;
    return true;
}

static void hold_stop(uint8_t reason)
{
#if BASIC_PRO_MODE && !BASIC_A2_MODE
    switch (reason) {
    case 1U: robot_fault_raise(ROBOT_FAULT_REMOTE); break;
    case 2U: robot_fault_raise(ROBOT_FAULT_LEG_TRACKING); break;
    case 3U: robot_fault_raise(ROBOT_FAULT_LEG_FEEDBACK); break;
    case 5U: robot_fault_raise(ROBOT_FAULT_LEG_CAN); break;
    default: break;
    }
#endif
    /* Capture BEFORE disable replies overwrite the evidence; retain on stop. */
    dm_hold_exit_tick = HAL_GetTick();
    dm_hold_exit_elapsed = (uint32_t)(dm_hold_exit_tick - hold_started);
    dm_hold_last_exit_reason = reason;
    dm_hold_exit_missing_mask = dm_hold_exit_disabled_mask = 0;
    for (unsigned i = 0; i < 4U; ++i) {
        dm_feedback_t fb = {0};
        if (!dm_feedback_read(i, &fb)) dm_hold_exit_missing_mask |= 1U << i;
        dm_hold_exit_feedback[i] = fb;
        dm_hold_exit_target[i] = hold_target[i];
        if (fb.state != 1U) dm_hold_exit_disabled_mask |= 1U << i;
    }
#if DM_LEG_TEACH_ONLY || BASIC_LEG_HEIGHT_CONTROL
    dm_leg_teach_phase=3;
#endif
#if BASIC_LEG_HEIGHT_CONTROL
    leg_balance_geometry_ready=false;
    hold_manual_recent=false;
#endif
    stop_dm_all();
    hold_active = false;
    hold_armed = false;
    hold_fault = true;
    dm_hold_state = 3;
    dm_hold_reason = reason;
}

static void hold_poll(void)
{
    if ((uint32_t)(HAL_GetTick() - hold_last_poll) >= DM_MONITOR_POLL_MS) {
        dm_special(hold_poll_motor, 0xFD);
        hold_poll_motor = (hold_poll_motor + 1U) % 4U;
        hold_last_poll = HAL_GetTick();
    }
    if (dm_feedback_ready(false)) compute_leg_position();
    else leg_geometry_valid = false;
}

static void hold_test_tick(void)
{
    bool online = remote_control_is_online() != 0;
    uint8_t sw = leg_move.chassis_RC->rc.s[1];
    uint32_t elapsed;
    leg_running = false; /* Only the explicit joint bench gate may grant wheel readiness. */
    if(!BASIC_PRO_MODE && DM_WHEEL_JOINT_TEST && hold_active && wheel_test_state==3U){
        hold_stop(7);hold_poll();return;
    }
    if (online && sw == 1U) {
        if (hold_active) hold_stop(0);
        hold_active = false;
        hold_armed = true;
        hold_fault = false;
        dm_hold_state = 1;
        dm_hold_reason = 0;
        hold_poll();
        return;
    }
    if(BASIC_PRO_MODE && basic_pro_leg_stop_request){
        if(hold_active)hold_stop(8);
        hold_armed=false;hold_poll();return;
    }
    if (!online || sw != 3U || hold_fault) {
        if (hold_active) hold_stop(!online ? 1U : 0U);
        hold_armed = false;
        if (!hold_fault) dm_hold_state = 0;
        hold_poll();
        return;
    }
    if (!hold_armed) { dm_hold_state = 0; hold_poll(); return; }
    if (!hold_active) {
        /* Reject repeated attempts without replacing the completed run evidence. */
        if (!BASIC_PRO_MODE && (DM_HEIGHT_TEST || DM_WHEEL_JOINT_TEST) && height_test_consumed) {
            hold_armed = false;
            hold_fault = true;
            dm_hold_state = 3;
            dm_hold_reason = 6; /* Already consumed; original exit retained. */
            hold_poll();
            return;
        }
#if BASIC_PRO_MODE
        extern volatile uint8_t INS_calibration_state;
        if(INS_calibration_state!=2U){hold_poll();return;}
#endif
        if (!dm_feedback_ready(false)) { hold_poll(); return; }
        for (unsigned i = 0; i < 4U; ++i) {
            dm_feedback_t fb;
            if (!dm_feedback_read(i, &fb)) { hold_stop(3); return; }
            dm_joint_hold_peak_error[i]=0;
            hold_target[i] = dm_joint_position(i, fb.position);
            if (!isfinite(hold_target[i]) || hold_target[i] < DM_START_CAPTURE_MIN_RAD ||
                hold_target[i] > dm_joint_config[i].maximum) { hold_stop(2); return; }
        }
        if(!dm_capture_startup_bounds(hold_target)){hold_stop(2);return;} /* 捕获现有姿态，不在使能时自动拉回旧下限 */
#if DM_LEG_TEACH_ONLY || BASIC_LEG_HEIGHT_CONTROL
        if(fabsf((float)leg_move.chassis_RC->rc.ch[CHASSIS_LENGTH_CHANNEL])>80 || !leg_teach_prepare(hold_target)){hold_stop(2);return;}
        body_roll_reset();
#endif
#if BASIC_LEG_HEIGHT_CONTROL
        /* Retain the proven balance angular datum at captured pose, then use
         * physical signed geometry as joints move. Never feed fabs(q) to balance. */
        double oa,ol,oh,ob,rl,rh;
        float lx,lh,rx,hh;
        compute_leg(hold_target[0],hold_target[1],&oa,&ol,&oh);
        compute_leg(hold_target[3],hold_target[2],&ob,&rl,&rh);
        if(!leg_signed_pose(hold_target[0],hold_target[1],&lx,&lh)||
           !leg_signed_pose(hold_target[3],hold_target[2],&rx,&hh)||!isfinite(oa)||!isfinite(ob)){hold_stop(2);return;}
        leg_balance_geometry_bias=(oa+ob-atan2f(lh,lx)-atan2f(hh,rx))*.5f;
        /* 直立参考在本次启动时锁定，升降和调平仍可通过实测腿角影响车体。 */
        leg_balance_level_neutral_rad=(float)((oa+ob)*0.5-M_PI*0.5);
        leg_balance_geometry_ready=true;
#endif
        if (DM_HEIGHT_TEST && !height_test_prepare()) { hold_stop(2); return; }
        if (!BASIC_PRO_MODE && (DM_HEIGHT_TEST || DM_WHEEL_JOINT_TEST)) height_test_consumed = true;
        hold_started = HAL_GetTick();
        hold_active = true;
        for (unsigned i = 0; i < 4U; ++i) {
            if (!remote_control_is_online()) { hold_stop(1); return; }
            if (leg_move.chassis_RC->rc.s[1] != 3U) { hold_stop(0); return; }
            if (!dm_position(i, hold_target[i]) || !dm_special(i, 0xFC)) { hold_stop(5); return; }
        }
        dm_hold_state = 2;
    }
    uint32_t now=HAL_GetTick();
    elapsed=(uint32_t)(now-hold_started);
#if BASIC_LEG_HEIGHT_CONTROL
    if (!hold_manual_target_pending(now)) hold_manual_recent=false;
#endif
    const float error_limit=hold_position_error_limit(now);
    if (!BASIC_PRO_MODE && elapsed >= (DM_HEIGHT_TEST ? DM_HEIGHT_TEST_DURATION_MS : DM_HOLD_DURATION_MS)) { hold_stop(4); return; }
    if (!dm_feedback_ready(false) ||
        (elapsed >= DM_HOLD_ENABLE_GRACE_MS && !dm_feedback_ready(true))) { hold_stop(3); return; }
    for (unsigned i = 0; i < 4U; ++i) {
        dm_feedback_t fb;
        if (!dm_feedback_read(i, &fb)) { hold_stop(3); return; }
        float q = dm_joint_position(i, fb.position);
        if(isfinite(q) && fabsf(q-hold_target[i])>dm_joint_hold_peak_error[i])dm_joint_hold_peak_error[i]=fabsf(q-hold_target[i]);
        if (!isfinite(q) || fabsf(q - hold_target[i]) > error_limit) { hold_stop(2); return; }
    }
    compute_leg_position();
    if (!leg_geometry_valid) { hold_stop(2); return; }
    if (DM_HEIGHT_TEST) {
        float dl=leg_move.Reality_left_heigth-height_base_left;
        float dr=leg_move.Reality_right_heigth-height_base_right;
        if (fabsf(dl-dm_height_offset_mm) > DM_HEIGHT_TEST_TRACKING_ERROR_MM ||
            fabsf(dr-dm_height_offset_mm) > DM_HEIGHT_TEST_TRACKING_ERROR_MM) { hold_stop(2); return; }
        if (dl < dm_height_min_left_mm) dm_height_min_left_mm=dl;
        if (dr < dm_height_min_right_mm) dm_height_min_right_mm=dr;
        if (dl > dm_height_peak_left_mm) dm_height_peak_left_mm=dl;
        if (dr > dm_height_peak_right_mm) dm_height_peak_right_mm=dr;
    }
#if DM_LEG_TEACH_ONLY || BASIC_LEG_HEIGHT_CONTROL
    float actual_q[4];
    for(unsigned i=0;i<4;i++){dm_feedback_t fb;if(!dm_feedback_read(i,&fb)){hold_stop(3);return;}actual_q[i]=dm_joint_position(i,fb.position);}
    body_level_monitor_tick(actual_q,leg_move.chassis_INS_angle[2],leg_move.chassis_INS_angle[1]); /* 仅发布观测，不改hold_target */
    bool height_motion_allowed=elapsed>=DM_HOLD_ENABLE_GRACE_MS; /* 使能宽限期结束后才考虑允许调腿 */
#if BASIC_LEG_HEIGHT_CONTROL
    /* 行驶时按轮控的动态俯仰目标判定稳定性，允许行驶与手动升降同时进行。 */
    height_motion_allowed = height_motion_allowed && basic_pro_state == 2U &&
        basic_pro_start_phase != 1U && basic_pro_control_ready &&
        fabsf(basic_pro_cascade_diag[2]) < 3.0f && fabsf(basic_pro_diag[3]) < 18.0f &&
        fabsf(basic_pro_diag[10]) < 5.0f;
#endif
    int height_rc=leg_move.chassis_RC->rc.ch[CHASSIS_LENGTH_CHANNEL];
    float next_target[4];
    for (unsigned i=0;i<4U;++i) next_target[i]=hold_target[i];
#if BASIC_LEG_HEIGHT_CONTROL
    const float prior_height=leg_teach_s;
#endif
    /* 调平启用后由联合规划统一提交四关节目标。 */
    if(!body_roll_active){
        if(!leg_teach_update(leg_move.chassis_RC->rc.ch[CHASSIS_LENGTH_CHANNEL],DM_CONTROL_PERIOD_MS*.001f,
            height_motion_allowed,actual_q,next_target)){hold_stop(2);return;}
    }
#if BASIC_LEG_HEIGHT_CONTROL
    float level_dt = DM_CONTROL_PERIOD_MS * .001f;
    bool leg_centered = fabsf((float)height_rc) <= 80.0f;
    bool balanced = elapsed >= DM_HOLD_ENABLE_GRACE_MS && basic_pro_state == 2U &&
                    basic_pro_start_phase != 1U && basic_pro_control_ready;
    bool steering_centered = fabsf((float)leg_move.chassis_RC->rc.ch[0]) <= 30.0f;
    bool drive_centered = fabsf((float)leg_move.chassis_RC->rc.ch[1]) <= 10.0f;
    bool braking = basic_pro_level_motion[0] != 0.0f;
    bool stationary = balanced && steering_centered && drive_centered && !braking &&
                      fabsf(basic_pro_diag[4]) < 30.0f && fabsf(basic_pro_diag[5]) < 10.0f &&
                      fabsf(basic_pro_diag[14]) < 15.0f && fabsf(basic_pro_diag[3]) < 10.0f;
    float wheel_lean = basic_pro_level_motion[2];
    bool creep = body_roll_active && balanced && steering_centered && !drive_centered &&
                 isfinite(wheel_lean) && fabsf(wheel_lean) <= 1.0f &&
                 body_level_creep_eligible(basic_pro_level_motion[1], basic_pro_diag[5], basic_pro_diag[4],
                                          basic_pro_diag[14], basic_pro_diag[3], braking);
    body_level_drive_wait = creep ? fminf(body_level_drive_wait + level_dt, .35f) : 0.0f;
    bool moving_level = body_level_drive_wait >= .35f;
    float pitch_reference = moving_level ? wheel_lean : 0.0f;
    body_level_motion_diag[0] = moving_level ? 2.0f : (stationary ? 1.0f : 0.0f);
    body_level_motion_diag[1] = pitch_reference;
    body_level_motion_diag[2] = body_level_drive_wait;
    body_roll_sample_t roll_sample;
    taskENTER_CRITICAL();
    roll_sample=body_roll_latest;
    taskEXIT_CRITICAL();
    roll_sample.valid=roll_sample.valid &&
        (uint32_t)(HAL_GetTick()-roll_sample.tick)<=BODY_ROLL_SAMPLE_TIMEOUT_MS;
    /* 横滚任务给差动速度，腿控统一合成升降与调平并提交四关节。 */
    body_roll_update(actual_q,next_target,&roll_sample,leg_move.chassis_INS_angle[1],
                     level_dt,balanced,stationary || moving_level,pitch_reference,moving_level,
                     height_rc,height_motion_allowed);
#endif
    uint32_t irq=__get_PRIMASK();__disable_irq();
#if BASIC_LEG_HEIGHT_CONTROL
    const bool manual_input=height_motion_allowed && leg_height_motion_ready && !leg_centered;
    if (manual_input && leg_teach_s!=prior_height) {
        hold_manual_advance_tick=HAL_GetTick();
        hold_manual_recent=true;
    }
#endif
    for (unsigned i=0;i<4U;++i) hold_target[i]=next_target[i];
    __set_PRIMASK(irq);
#endif
    if (DM_HEIGHT_TEST && !height_test_update(elapsed)) { hold_stop(2); return; }
#if BASIC_LEG_HEIGHT_CONTROL
    bool manual_height=manual_input || hold_manual_target_pending(HAL_GetTick());
#else
    bool manual_height=false;
#endif
    for (unsigned i = 0; i < 4U; ++i) {
        bool sent=manual_height ? dm_position_for_height(i,hold_target[i]) : dm_position(i,hold_target[i]);
        if (!sent) { hold_stop(5); return; }
    }
}

/* Bench gate is independent from normal vehicle balance readiness. */
bool leg_wheel_bench_ready(void)
{
    uint32_t why=0;
    if(!DM_WHEEL_JOINT_TEST)why|=1U;
    if(!hold_active)why|=2U;
    if(hold_fault)why|=4U;
    if(dm_hold_state!=2U)why|=8U;
    if((uint32_t)(HAL_GetTick()-hold_started)<DM_WHEEL_HOLD_SETTLE_MS)why|=16U;
    if(!remote_control_is_online())why|=32U;
    if(leg_move.chassis_RC->rc.s[1]!=3U)why|=64U;
    if(!leg_geometry_valid)why|=128U;
    if((uint32_t)(HAL_GetTick()-leg_geometry_tick)>DM_FEEDBACK_TIMEOUT_MS)why|=256U;
    if(!dm_feedback_ready(true))why|=512U;
    if(DM_HEIGHT_TEST && (dm_height_phase!=3U ||
       (uint32_t)(HAL_GetTick()-hold_started)<1000U+DM_HEIGHT_RAMP_MS+DM_WHEEL_HOLD_SETTLE_MS ||
       fabsf(dm_height_offset_mm-DM_HEIGHT_TEST_DELTA_MM)>0.001f))why|=8192U;
    if(why){leg_bench_not_ready_mask=why;return false;}
    float target_snapshot[4];
    uint32_t irq=__get_PRIMASK();__disable_irq();
    const float error_limit=hold_position_error_limit(HAL_GetTick());
    for(unsigned i=0;i<4U;++i) target_snapshot[i]=hold_target[i];
    __set_PRIMASK(irq);
    for(unsigned i=0;i<4U;++i){
        dm_feedback_t fb;
        if(!dm_feedback_read(i,&fb)){leg_bench_not_ready_mask=1024U;return false;}
        float q=dm_joint_position(i,fb.position);
        if(!isfinite(q) || fabsf(q-target_snapshot[i])>error_limit){leg_bench_not_ready_mask=4096U;return false;}
    }
    leg_bench_not_ready_mask=0;return true;
}

void send_dm_motor_target(void) {
    leg_send_ok = false;
    limit_angle();
    for (unsigned i = 0; i < 4; ++i)
        if (!isfinite(leg_move.DM_MotorTarget_angle[i])) return;
    for (unsigned i = 0; i < 4; ++i) {
        /* Limit command slew to the same maximum rate as the drive. */
        float target = leg_move.DM_MotorTarget_angle[i];
        float previous = leg_move.last_MI_MotorTarget_angle[i];
        float step = DM_SPEED_LIMIT_RAD_S * DM_CONTROL_PERIOD_MS / 1000.0f;
        if (target > previous + step) target = previous + step;
        if (target < previous - step) target = previous - step;
        if (!dm_position(i, target)) return;
        leg_move.last_MI_MotorTarget_angle[i] = target;
    }
    leg_send_ok = true;
}

void Leg_control_task(void const *argument) {
    TickType_t wake;
    bool armed = false, fault = false;
    uint32_t last_probe = 0;
    unsigned monitor_motor = 0;
    (void)argument;
    vTaskDelay(pdMS_TO_TICKS(1500));
    leg_controlint();
    wake = xTaskGetTickCount();
    for (;;) {
        if (DM_HOLD_TEST && !DM_FEEDBACK_ONLY) {
            hold_test_tick();
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(DM_CONTROL_PERIOD_MS));
            continue;
        }
        if (DM_FEEDBACK_ONLY) {
            /* Disable commands solicit state without enabling torque output.
             * Poll one motor per tick; all four are visited every 40 ms.
             * Ignore the run switch in this firmware variant.
             */
            leg_running = false;
            if ((uint32_t)(HAL_GetTick() - last_probe) >= DM_MONITOR_POLL_MS) {
                dm_special(monitor_motor, 0xFD);
                monitor_motor = (monitor_motor + 1U) % 4U;
                last_probe = HAL_GetTick();
            }
            if (dm_feedback_ready(false)) compute_leg_position();
            else leg_geometry_valid = false;
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(DM_CONTROL_PERIOD_MS));
            continue;
        }
        bool run = leg_switch_run();
        bool stopped = leg_move.chassis_RC->rc.s[1] == 1U && !toe_is_error(DBUS_TOE);
        if (stopped) { armed = true; fault = false; }
        if (!run && !stopped) {
            armed = false;
            if (leg_running) fault = true;
        }
        if (!DM_CALIBRATION_CONFIRMED || !run || fault) {
            if (leg_running) stop_dm_all();
        } else if (!leg_running && armed) {
            /* A disable probe requests ordinary state feedback without motion. */
            if ((uint32_t)(HAL_GetTick() - last_probe) >= 40U) {
                for (unsigned i = 0; i < 4; ++i) dm_special(i, 0xFD);
                last_probe = HAL_GetTick();
            }
            if (dm_feedback_ready(false)) {
                bool ok = true;
                for (unsigned i = 0; i < 4; ++i) {
                    dm_feedback_t fb;
                    dm_feedback_read(i, &fb);
                    float q = dm_joint_position(i, fb.position);
                    if (!isfinite(q) || q < dm_joint_config[i].minimum || q > dm_joint_config[i].maximum) ok = false;
                    leg_move.last_MI_MotorTarget_angle[i] = q;
                }
                if (ok) {
                    for (unsigned i = 0; i < 4; ++i) {
                        if (!leg_switch_run() || !dm_special(i, 0xFC) ||
                            !dm_position(i, leg_move.last_MI_MotorTarget_angle[i])) { ok = false; break; }
                    }
                    if (ok) {
                        uint32_t started = HAL_GetTick();
                        while (!dm_feedback_ready(true) &&
                               (uint32_t)(HAL_GetTick() - started) < DM_FEEDBACK_TIMEOUT_MS) {
                            if (!leg_switch_run()) { ok = false; break; }
                            vTaskDelay(1);
                        }
                        ok = ok && dm_feedback_ready(true);
                        if (ok) { compute_leg_position(); ok = leg_geometry_valid; }
                    }
                    if (ok) {
                        requested_height_mm = leg_move.car_heigth;
                        leg_running = true; armed = false;
                    }
                    else { stop_dm_all(); fault = true; }
                }
            }
        } else if (leg_running) {
            if (!dm_feedback_ready(true)) { stop_dm_all(); fault = true; }
            else {
                compute_leg_position();
                if (leg_geometry_valid) {
                    leg_length_control();
                    Target_angle_calculation();
                    if (leg_geometry_valid) send_dm_motor_target();
                    else leg_send_ok = false;
                } else leg_send_ok = false;
                if (!leg_send_ok) { stop_dm_all(); fault = true; }
            }
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(DM_CONTROL_PERIOD_MS));
    }
}
