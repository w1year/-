#include "CAN_receive.h"
#include "main.h"
#include "cybergear.h"
#include "dm_motor.h"
#include "dm_config.h"
#include "remote_control.h"
#include "cmsis_os.h"
#include "INS_task.h"
#include <math.h>

static bool wheel_test_send(uint16_t id, uint8_t data[8]);

float rmp;
// 外部声明CAN总线句柄
extern CAN_HandleTypeDef hcan1;


/*后加的--------------------------------------------*/
extern CAN_HandleTypeDef hcan2;

#define get_motor_measure(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
    }
	


static motor_measure_t      gimbal_motor_chassis[8];
static CAN_TxHeaderTypeDef  gimbal_tx_message;
static uint8_t              gimbal_can_send_data[8];
static CAN_TxHeaderTypeDef  chassis_tx_message;
static uint8_t              chassis_can_send_data[8];

void NX_stm(motor_measure_t *ptr,uint8_t data[])
	{
		ptr->NX_given_current_P = (uint16_t)((data)[1] << 8 | (data)[0]);
		ptr->NX_given_current_Y = (uint16_t)((data)[3] << 8 | (data)[2]);
		ptr->flag = data[4];
	}


uint16_t data[8];		
	
//void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
//{
//    static void wheel_test_observe(unsigned i, const uint8_t *bytes);
CAN_RxHeaderTypeDef rx_header;
//    uint8_t rx_data[8];

//    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);

//    switch (rx_header.StdId)
//    {
//			
//				case 0x601:{
//					data[0] = (uint16_t)((rx_data)[1] << 8 | (rx_data)[0]);
//					data[1] = (uint16_t)((rx_data)[3] << 8 | (rx_data)[2]);
//					data[2] = rx_data[4];
//					NX_stm(&gimbal_motor_chassis[7], rx_data);
//					break;
//				}
//			

//				case CAN_YAW_MOTOR_ID:
//        case CAN_PIT_MOTOR_ID:
//        case CAN_TRIGGER_MOTOR_ID:
//        {
//            static uint8_t i = 0;
//            // 获取电机id
//            i = rx_header.StdId - CAN_3508_M1_ID;
//            get_motor_measure(&gimbal_motor_chassis[i], rx_data);
////            detect_hook(CHASSIS_MOTOR1_TOE + i);
//            break;
//        }

//        default:
//        {
//            break;
//        }
//    }
//}



void CAN_cmd_NX(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box;
    chassis_tx_message.StdId = 0x07FF;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08;
    chassis_can_send_data[0] = motor1 >> 8;
    chassis_can_send_data[1] = motor1;
    chassis_can_send_data[2] = motor2 >> 8;
    chassis_can_send_data[3] = motor2;
    chassis_can_send_data[4] = motor3 >> 8;
    chassis_can_send_data[5] = motor3;
    chassis_can_send_data[6] = motor4 >> 8;
    chassis_can_send_data[7] = motor4;

    HAL_CAN_AddTxMessage(&hcan1, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}

void CAN_cmd_gimbal(int16_t yaw, int16_t pitch, int16_t shoot, int16_t rev)
{
    uint32_t send_mail_box;
    gimbal_tx_message.StdId = CAN_GIMBAL_ALL_ID;
    gimbal_tx_message.IDE = CAN_ID_STD;
    gimbal_tx_message.RTR = CAN_RTR_DATA;
    gimbal_tx_message.DLC = 0x08;
    gimbal_can_send_data[0] = (yaw >> 8);
    gimbal_can_send_data[1] = yaw;
    gimbal_can_send_data[2] = (pitch >> 8);
    gimbal_can_send_data[3] = pitch;
    gimbal_can_send_data[4] = (shoot >> 8);
    gimbal_can_send_data[5] = shoot;
    gimbal_can_send_data[6] = (rev >> 8);
    gimbal_can_send_data[7] = rev;
    HAL_CAN_AddTxMessage(&GIMBAL_CAN, &gimbal_tx_message, gimbal_can_send_data, &send_mail_box);
}







const motor_measure_t *getNX_point(void){
	  return &gimbal_motor_chassis[7];
}

const motor_measure_t *get_yaw_gimbal_motor_measure_point(void)
{
    return &gimbal_motor_chassis[4];
}
const motor_measure_t *get_pitch_gimbal_motor_measure_point(void)
{
    return &gimbal_motor_chassis[5];
}
const motor_measure_t *get_trigger_motor_measure_point(void)
{
    return &gimbal_motor_chassis[6];
}








/*-----------------------------*/

// 更新电机数据
void get_9025motor_measure(motor_measure_t *ptr, uint8_t *rx_data)
{
    // 解析电机温度（temperature）
    ptr->last_ecd = ptr->ecd;
    ptr->ecd = (uint16_t)(((uint16_t)rx_data[7] << 8) | rx_data[6]);
    ptr->temperate = (int8_t)rx_data[1]; // 第二个字节即为温度数据
    // 解析转矩电流值（iq）
    ptr->given_current = (int16_t)((rx_data[3] << 8) | rx_data[2]); 
    // 解析电机转速（speed）
    ptr->speed_rpm = (int16_t)((rx_data[5] << 8) | rx_data[4]);
}

void get_Mimotor_measure(MI_Motor *ptr, uint8_t *rx_data)
{
//	Data.Speed = (Rx->Data[5]<<8)|Rx->Data[4];
    // 解析接收到的数据并存储到MI_Motor结构体中
    ptr->Angle = uint16_to_float((rx_data[0] << 8) | rx_data[1], MIN_P, MAX_P, 16) * 3;
    ptr->Speed = uint16_to_float((rx_data[2] << 8) | rx_data[3], V_MIN, V_MAX, 16);
    ptr->Torque = uint16_to_float((rx_data[4] << 8) | rx_data[5], T_MIN, T_MAX, 16);
    ptr->Temp = (rx_data[6] << 8 | rx_data[7]) * Temp_Gain;
}

// 定义底盘电机测量数据数组
motor_measure_t motor_chassis[2];
volatile uint32_t wheel_feedback_count[2], wheel_feedback_tick[2];
volatile uint32_t wheel_monitor_tx_errors;
/* In-memory CAN trace; retained after test exit. No peripheral reads by host. */
typedef struct {
    uint32_t tick;
    uint16_t id;
    uint8_t direction, dlc; /* 0 RX, 1 TX with TXOK */
    uint8_t bytes[8];
} wheel_trace_entry_t;
volatile wheel_trace_entry_t wheel_trace[2048];
volatile uint32_t wheel_trace_head, wheel_trace_count;
volatile uint8_t wheel_trace_frozen;
static void wheel_trace_record(uint8_t direction, uint16_t id, uint8_t dlc, const uint8_t *bytes)
{
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    if (!wheel_trace_frozen) {
        uint32_t n=wheel_trace_head;
        wheel_trace[n].tick=HAL_GetTick();
        wheel_trace[n].id=id;
        wheel_trace[n].direction=direction;
        wheel_trace[n].dlc=dlc;
        for(unsigned j=0;j<8U;++j)wheel_trace[n].bytes[j]=j<dlc ? bytes[j] : 0;
        wheel_trace_head=(n+1U)%2048U;
        if(wheel_trace_count<2048U)wheel_trace_count++;
    }
    __set_PRIMASK(irq);
}
/* Slots: status2, status1, live speed PID, speed limit, speed ramp,
 * stored speed PID, stored maximum speed. All requests are reads. */
volatile uint8_t wheel_diag_raw[2][7][8];
volatile uint32_t wheel_diag_count[2][7];
volatile uint8_t wheel_compat_pid_raw[2][8];
volatile uint32_t wheel_compat_pid_count[2];
volatile uint8_t wheel_acceleration_raw[2][8];
volatile uint32_t wheel_acceleration_count[2];
static void wheel_diag_receive(unsigned i, const uint8_t *bytes)
{
    unsigned slot;
    if(bytes[0]==0x33){
        for(unsigned j=0;j<8U;++j)wheel_acceleration_raw[i][j]=bytes[j];
        wheel_acceleration_count[i]++;
        return;
    }
    if(bytes[0]==0x30){
        for(unsigned j=0;j<8U;++j)wheel_compat_pid_raw[i][j]=bytes[j];
        wheel_compat_pid_count[i]++;
        return;
    }
    if (bytes[0]==0x9C || bytes[0]==0xA2) slot=0;
    else if(bytes[0]==0x9A)slot=1;
    else if(bytes[0]==0xC0 && bytes[1]==0x0B)slot=2;
    else if(bytes[0]==0xC0 && bytes[1]==0x20)slot=3;
    else if(bytes[0]==0xC0 && bytes[1]==0x26)slot=4;
    else if(bytes[0]==0x40 && bytes[1]==0xA4)slot=5;
    else if(bytes[0]==0x40 && bytes[1]==0x05 && bytes[2]==0xE2)slot=6;
    else return;
    for(unsigned j=0;j<8U;++j)wheel_diag_raw[i][slot][j]=bytes[j];
    wheel_diag_count[i][slot]++;
}

// 定义底盘CAN消息头
static CAN_TxHeaderTypeDef chassis_tx_message;
// 定义底盘CAN消息数据
static uint8_t chassis_can_send_data[8];
// 定义变量用于存储Mimotor的ID
uint32_t mi_moto_id;
// 外部声明MI_Motor数组
extern MI_Motor XMI_MOTOR[4];
int a =0;
// CAN接收中断回调函数
static void wheel_test_observe(unsigned i, const uint8_t *bytes);
CAN_RxHeaderTypeDef rx_header;
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef header;
    uint8_t bytes[8] = {0};
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U) {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, bytes) != HAL_OK) break;
        if (hcan==&hcan1 && header.IDE==CAN_ID_STD &&
            (header.StdId==0x141U || header.StdId==0x143U))
            wheel_trace_record(0,(uint16_t)header.StdId,(uint8_t)header.DLC,bytes);
        if (header.RTR != CAN_RTR_DATA || header.DLC != 8U || header.IDE != CAN_ID_STD) continue;
        if (hcan == &hcan1) {
            switch (header.StdId) {
            case 0x141:
                wheel_diag_receive(0, bytes);
                if (bytes[0] == 0xA1 || bytes[0] == 0xA2 || bytes[0] == 0x9C) {
                    wheel_test_observe(0, bytes);
                    get_9025motor_measure(&motor_chassis[0], bytes);
                    wheel_feedback_tick[0] = HAL_GetTick();
                    wheel_feedback_count[0]++;
                }
                break;
            case 0x143:
                wheel_diag_receive(1, bytes);
                if (bytes[0] == 0xA1 || bytes[0] == 0xA2 || bytes[0] == 0x9C) {
                    wheel_test_observe(1, bytes);
                    get_9025motor_measure(&motor_chassis[1], bytes);
                    wheel_feedback_tick[1] = HAL_GetTick();
                    wheel_feedback_count[1]++;
                }
                break;
            default: dm_receive((uint16_t)header.StdId, bytes); break;
            }
        } else if (hcan == &hcan2) {
            switch (header.StdId) {
            case 0x601:
                data[0] = ((uint16_t)bytes[1] << 8) | bytes[0];
                data[1] = ((uint16_t)bytes[3] << 8) | bytes[2];
                data[2] = bytes[4];
                NX_stm(&gimbal_motor_chassis[7], bytes);
                break;
            case CAN_YAW_MOTOR_ID:
            case CAN_PIT_MOTOR_ID:
            case CAN_TRIGGER_MOTOR_ID: {
                uint8_t i = header.StdId - CAN_3508_M1_ID;
                get_motor_measure(&gimbal_motor_chassis[i], bytes);
                break;
            }
            default: break;
            }
        }
    }
}

// 发送9025电机使能命令
bool send_9025motor_enable_command(uint8_t motor_id)
{
    uint8_t bytes[8]={0x88};
    return wheel_test_send(0x140U+motor_id,bytes);
}

// 发送9025电机关闭命令
bool send_9025motor_off_command(uint8_t motor_id)
{
    uint8_t bytes[8]={0x80};
    return wheel_test_send(0x140U+motor_id,bytes);
}

// 发送9025电机转矩控制命令
bool send_9025torque_control_command(uint8_t motor_id, int16_t iqControl)
{
    if(iqControl>2048)iqControl=2048;
    if(iqControl<-2048)iqControl=-2048;
    uint8_t bytes[8]={0xA1,0,0,0,(uint8_t)iqControl,(uint8_t)((uint16_t)iqControl>>8),0,0};
    return wheel_test_send(0x140U+motor_id,bytes);
}

// 转动两个电机
bool send_9025speed_control_command(uint8_t motor_id,int32_t centidps,int16_t iq_limit)
{
    if((motor_id!=1U && motor_id!=3U) || iq_limit<0 || iq_limit>2048)return false;
    if(centidps>24000)centidps=24000;
    if(centidps<-24000)centidps=-24000;
    uint8_t b[8]={0xA2,0,(uint8_t)iq_limit,(uint8_t)((uint16_t)iq_limit>>8),0,0,0,0};
    for(unsigned j=0;j<4U;++j)b[4+j]=(uint32_t)centidps>>(8U*j);
    return wheel_test_send(0x140U+motor_id,b);
}

void CAN_cmd_chassis(int iqControl_1, int iqControl_2)
{   
    uint32_t send_mail_box;
    // 构建CAN消息数据
    chassis_tx_message.IDE = CAN_ID_STD; // 使用标准的11位CAN ID
    chassis_tx_message.StdId = 0x280; // 设置CAN ID为0x280
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08; // 数据长度为8字节
    chassis_can_send_data[0] = (uint8_t)(iqControl_1 & 0xFF);          // 转矩电流1 控制值低字节
    chassis_can_send_data[1] = (uint8_t)((iqControl_1 >> 8) & 0xFF);   // 转矩电流1 控制值高字节
    chassis_can_send_data[2] = (uint8_t)(iqControl_2 & 0xFF);          // 转矩电流2 控制值低字节
    chassis_can_send_data[3] = (uint8_t)((iqControl_2 >> 8) & 0xFF);   // 转矩电流2 控制值高字节
		chassis_can_send_data[4] = (uint8_t)(iqControl_2 & 0xFF);          // 转矩电流2 控制值低字节
    chassis_can_send_data[5] = (uint8_t)((iqControl_2 >> 8) & 0xFF);   // 转矩电流2 控制值高字节
    // 发送CAN消息
    HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}

// 获取底盘电机测量数据指针
bool wheel_control_feedback_ready(void)
{
    uint32_t now=HAL_GetTick();
    for(unsigned i=0;i<2U;++i)
        if(!wheel_feedback_count[i] || (uint32_t)(now-wheel_feedback_tick[i])>DM_FEEDBACK_TIMEOUT_MS)return false;
    return true;
}

const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
    return &motor_chassis[(i & 0x01)];
}


/* Close and read diagnostics; never enable or issue motion here. */
static void wheel_status_tick(void)
{
    static uint32_t last;
    static uint8_t phase;
    uint8_t bytes[8] = {0};
    CAN_TxHeaderTypeDef header = {0};
    if ((uint32_t)(HAL_GetTick()-last) < 20U) return;
    last = HAL_GetTick();
    header.StdId = (phase & 1U) ? 0x143U : 0x141U;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8U;
    switch(phase/2U) {
    case 0: bytes[0]=0x80;break;
    case 1: bytes[0]=0x9C;break;
    case 2: bytes[0]=0x9A;break;
    case 3: bytes[0]=0xC0;bytes[1]=0x0B;break;
    case 4: bytes[0]=0xC0;bytes[1]=0x20;break;
    case 5: bytes[0]=0xC0;bytes[1]=0x26;break;
    case 6: bytes[0]=0x40;bytes[1]=0xA4;break;
    case 7: bytes[0]=0x40;bytes[1]=0x05;bytes[2]=0xE2;break;
    case 8: bytes[0]=0x30;break;
    default: bytes[0]=0x33;break;
    }
    if (wheel_test_send((uint16_t)header.StdId,bytes))
        phase = (phase+1U) % 20U;
}

/* Error records remain writable after the motion trace freezes. */
extern volatile uint8_t wheel_test_state;
extern volatile uint32_t wheel_test_started;
volatile uint8_t wheel_tx_phase; /* 0 idle, 1 close, 2 configure, 3 run, 4 stop, 5 restore, 6 done */
volatile uint32_t wheel_tx_errors_at_start,wheel_tx_errors_at_exit;
typedef struct {
    uint32_t tick,esr,tsr,elapsed;
    uint16_t id;
    uint8_t opcode,phase,cause,state;
    uint16_t mailbox;
    uint8_t data[8];
} wheel_tx_error_t;
volatile wheel_tx_error_t wheel_tx_error_records[16];
volatile uint32_t wheel_tx_error_head;
static void wheel_tx_error_record(uint16_t id,const uint8_t data[8],uint8_t cause,uint32_t mailbox)
{
    uint32_t n=wheel_tx_error_head;
    wheel_tx_error_records[n].tick=HAL_GetTick();
    wheel_tx_error_records[n].esr=hcan1.Instance->ESR;
    wheel_tx_error_records[n].tsr=hcan1.Instance->TSR;
    wheel_tx_error_records[n].elapsed=HAL_GetTick()-wheel_test_started;
    wheel_tx_error_records[n].id=id;
    wheel_tx_error_records[n].opcode=data[0];
    wheel_tx_error_records[n].phase=wheel_tx_phase;
    wheel_tx_error_records[n].cause=cause; /* 1 pending timeout, 2 missing TXOK, 3 enqueue */
    wheel_tx_error_records[n].state=wheel_test_state;
    wheel_tx_error_records[n].mailbox=(uint16_t)mailbox;
    for(unsigned j=0;j<8U;++j)wheel_tx_error_records[n].data[j]=data[j];
    wheel_tx_error_head=(n+1U)%16U;
    ++wheel_monitor_tx_errors;
}

static bool wheel_test_send_locked(uint16_t id, uint8_t data[8])
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox, started = HAL_GetTick();
    header.StdId = id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8;
    do {
        uint32_t irq = __get_PRIMASK();
        HAL_StatusTypeDef result = HAL_BUSY;
        __disable_irq();
        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 0U)
            result = HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox);
        __set_PRIMASK(irq);
        if (result == HAL_OK) {
            uint32_t tx_started = HAL_GetTick();
            while (HAL_CAN_IsTxMessagePending(&hcan1, mailbox)) {
                if ((uint32_t)(HAL_GetTick() - tx_started) >= DM_TX_TIMEOUT_MS) {
                    wheel_tx_error_record(id,data,1,mailbox);
                    HAL_CAN_AbortTxRequest(&hcan1, mailbox);
                    return false;
                }
                osDelay(1);
            }
            uint32_t flag = mailbox == CAN_TX_MAILBOX0 ? CAN_FLAG_TXOK0 :
                (mailbox == CAN_TX_MAILBOX1 ? CAN_FLAG_TXOK1 : CAN_FLAG_TXOK2);
            if (__HAL_CAN_GET_FLAG(&hcan1, flag)) {
                wheel_trace_record(1,id,8,data);
                return true;
            }
            wheel_tx_error_record(id,data,2,mailbox);
            return false;
        }
        if (result == HAL_ERROR) break;
        osDelay(1);
    } while ((uint32_t)(HAL_GetTick() - started) < DM_TX_TIMEOUT_MS);
    wheel_tx_error_record(id,data,3,0);
    return false;
}

static bool wheel_test_send(uint16_t id,uint8_t data[8])
{
    if(!can1_tx_acquire(2)){wheel_tx_error_record(id,data,4,0);return false;}
    bool result=wheel_test_send_locked(id,data);
    can1_tx_release(2);
    return result;
}

volatile uint8_t wheel_test_state, wheel_test_reason;
volatile uint32_t wheel_test_started, wheel_test_exit_elapsed;
volatile int16_t wheel_test_peak_speed[2], wheel_test_exit_speed[2];
volatile uint16_t wheel_test_start_encoder[2], wheel_test_exit_encoder[2];
static bool wheel_test_consumed;
static uint32_t wheel_test_last;
static bool wheel_test_speed_sent;
volatile uint8_t wheel_test_speed_latch, wheel_test_travel_latch;
volatile uint32_t wheel_test_travel_counts;
volatile int16_t wheel_test_source_speed[2][2]; /* source 0 A1/A2, 1 9C */
volatile uint32_t wheel_test_source_tick[2][2], wheel_test_source_count[2][2];
static uint16_t wheel_test_last_encoder;
static uint16_t wheel_dual_last_encoder[2];
volatile uint32_t wheel_dual_travel_counts[2];

static void wheel_test_observe(unsigned i, const uint8_t *bytes)
{
    if(wheel_trace_frozen || (bytes[0]!=0xA1 && bytes[0]!=0xA2 && bytes[0]!=0x9C))return;
    unsigned source=bytes[0]==0x9C ? 1U : 0U;
    int16_t speed=(int16_t)((uint16_t)bytes[4] | ((uint16_t)bytes[5]<<8));
    wheel_test_source_speed[i][source]=speed;
    wheel_test_source_tick[i][source]=HAL_GetTick();
    wheel_test_source_count[i][source]++;
    if(wheel_test_state!=2U)return;
    int32_t magnitude=speed<0 ? -(int32_t)speed : speed;
    if(magnitude>wheel_test_peak_speed[i])wheel_test_peak_speed[i]=(int16_t)(magnitude>32767 ? 32767 : magnitude);
    if(magnitude>WHEEL_TEST_MAX_SPEED_DPS || (!WHEEL_DUAL_TEST && i!=WHEEL_TEST_INDEX && magnitude>3))wheel_test_speed_latch|=1U<<i;
    if(WHEEL_DUAL_TEST){
        uint16_t encoder=(uint16_t)bytes[6] | ((uint16_t)bytes[7]<<8);
        int32_t delta=(int16_t)(encoder-wheel_dual_last_encoder[i]);
        wheel_dual_last_encoder[i]=encoder;
        wheel_dual_travel_counts[i]+=(uint32_t)(delta<0 ? -delta : delta);
        if(wheel_dual_travel_counts[i]>wheel_test_travel_counts)wheel_test_travel_counts=wheel_dual_travel_counts[i];
        if(wheel_dual_travel_counts[i]>WHEEL_TEST_MAX_TRAVEL_COUNTS)wheel_test_travel_latch|=1U<<i;
    } else if(i==WHEEL_TEST_INDEX){
        uint16_t encoder=(uint16_t)bytes[6] | ((uint16_t)bytes[7]<<8);
        int32_t delta=(int16_t)(encoder-wheel_test_last_encoder);
        wheel_test_last_encoder=encoder;
        wheel_test_travel_counts+=(uint32_t)(delta<0 ? -delta : delta);
        if(wheel_test_travel_counts>WHEEL_TEST_MAX_TRAVEL_COUNTS)wheel_test_travel_latch=1;
    }
}


static bool wheel_accel_apply_for_drive(void);
static bool wheel_accel_restore_after_drive(void);
static bool wheel_pid_apply_for_drive(void);
static bool wheel_pid_restore_after_drive(void);
static bool wheel_dual_pid_restore(void);

static void wheel_test_stop(uint8_t reason)
{
    if(WHEEL_DUAL_TEST)wheel_tx_phase=4;
    uint8_t bytes[8] = {0x80};
    wheel_test_exit_elapsed = HAL_GetTick()-wheel_test_started;
    for (unsigned i=0;i<2U;++i) {
        wheel_test_exit_speed[i]=motor_chassis[i].speed_rpm;
        wheel_test_exit_encoder[i]=motor_chassis[i].ecd;
    }
    bool a=wheel_test_send(0x141,bytes);
    bool b=wheel_test_send(0x143,bytes);
    wheel_test_state=3; /* Stop observing motion before restoring parameters. */
    wheel_test_reason=(a && b) ? reason : 4U;
    if(WHEEL_ACCEL_TUNING_TEST) {
        if(!a || !b || !wheel_accel_restore_after_drive())wheel_test_reason=10;
    }
    if(WHEEL_PID_TUNING_TEST) {
        if(!a || !b)wheel_test_reason=10;
        else {
            if(WHEEL_DUAL_TEST)wheel_tx_phase=5;
            if(WHEEL_DUAL_TEST ? !wheel_dual_pid_restore() : !wheel_pid_restore_after_drive())wheel_test_reason=10;
        }
    }
    if(WHEEL_DUAL_TEST){wheel_tx_errors_at_exit=wheel_monitor_tx_errors;wheel_tx_phase=6;}
    wheel_trace_frozen=1;
}

static void wheel_drive_tick(void)
{
    const RC_ctrl_t *rc=get_remote_control_point();
    bool online=remote_control_is_online()!=0;
    uint32_t now=HAL_GetTick();
    uint8_t bytes[8]={0};
    const uint16_t id=0x140U+WHEEL_TEST_MOTOR_ID;
    if (wheel_test_state==2U) {
        if (wheel_test_speed_latch) {wheel_test_stop(3);return;}
        if (wheel_test_travel_latch) {wheel_test_stop(6);return;}
        if (!online) {wheel_test_stop(1);return;}
        if (rc->rc.s[1]!=3U) {wheel_test_stop(5);return;}
        if ((uint32_t)(now-wheel_test_started)>=WHEEL_TEST_DURATION_MS) {wheel_test_stop(0);return;}
        for(unsigned i=0;i<2U;++i) {
            int16_t speed=motor_chassis[i].speed_rpm;
            if (!wheel_feedback_count[i] || (uint32_t)(now-wheel_feedback_tick[i])>100U) {wheel_test_stop(2);return;}
            if (speed>wheel_test_peak_speed[i] || -speed>wheel_test_peak_speed[i])
                wheel_test_peak_speed[i]=speed<0 ? -speed : speed;
            if (speed>WHEEL_TEST_MAX_SPEED_DPS || speed<-WHEEL_TEST_MAX_SPEED_DPS || (i!=WHEEL_TEST_INDEX && (speed>3 || speed<-3))) {wheel_test_stop(3);return;}
        }
    } else {
        if (online && rc->rc.s[1]==1U && !wheel_test_consumed) wheel_test_state=1;
        if (wheel_test_state!=1U || !online || rc->rc.s[1]!=3U) {wheel_status_tick();return;}
        for(unsigned i=0;i<2U;++i) {
            if (!wheel_feedback_count[i] || (uint32_t)(now-wheel_feedback_tick[i])>100U ||
                motor_chassis[i].speed_rpm>3 || motor_chassis[i].speed_rpm<-3) {wheel_status_tick();return;}
        }
        wheel_test_consumed=true;
        wheel_test_started=now;
        for(unsigned i=0;i<2U;++i)wheel_test_start_encoder[i]=motor_chassis[i].ecd;
        /* Close both before staging a bounded speed command, then enable the selected wheel only. */
        bytes[0]=0x80;
        if (!wheel_test_send(0x141,bytes) || !wheel_test_send(0x143,bytes)) {wheel_test_stop(4);return;}
        if(WHEEL_ACCEL_TUNING_TEST && !wheel_accel_apply_for_drive()){wheel_test_stop(7);return;}
        if(WHEEL_PID_TUNING_TEST && !wheel_pid_apply_for_drive()){wheel_test_stop(7);return;}
        if(!remote_control_is_online() || rc->rc.s[1]!=3U){wheel_test_stop(1);return;}
        wheel_test_started=HAL_GetTick(); /* Exclude the closed-state parameter handshake. */
        if(!WHEEL_SPEED_SEND_ONCE) {
        bytes[0]=0xA2;
        bytes[2]=WHEEL_TEST_IQ_LIMIT & 0xFF;
        bytes[3]=(WHEEL_TEST_IQ_LIMIT >> 8) & 0xFF;
        int32_t speed=WHEEL_TEST_SPEED_CENTIDPS;
        if(WHEEL_TEST_RAMP_MS) {
            uint32_t elapsed=HAL_GetTick()-wheel_test_started;
            if(elapsed<WHEEL_TEST_RAMP_MS) speed=(int32_t)((int64_t)speed*elapsed/WHEEL_TEST_RAMP_MS);
        }
        for(unsigned j=0;j<4U;++j)bytes[4U+j]=(uint32_t)speed>>(8U*j);
        if (!wheel_test_send(id,bytes)) {wheel_test_stop(4);return;}
        }
        for(unsigned j=0;j<8U;++j)bytes[j]=0;
        bytes[0]=0x88;
        if (!wheel_test_send(id,bytes)) {wheel_test_stop(4);return;}
        uint32_t irq=__get_PRIMASK();
        __disable_irq();
        wheel_test_speed_latch=wheel_test_travel_latch=0;
        wheel_test_travel_counts=0;
        wheel_test_last_encoder=motor_chassis[WHEEL_TEST_INDEX].ecd;
        wheel_test_speed_sent=false;
        wheel_test_state=2;
        __set_PRIMASK(irq);
    }
    if ((uint32_t)(HAL_GetTick()-wheel_test_last)<20U)return;
    wheel_test_last=HAL_GetTick();
    if(!WHEEL_SPEED_SEND_ONCE || !wheel_test_speed_sent) {
    bytes[0]=0xA2;
    bytes[2]=WHEEL_TEST_IQ_LIMIT & 0xFF;
    bytes[3]=(WHEEL_TEST_IQ_LIMIT >> 8) & 0xFF;
    int32_t speed=WHEEL_TEST_SPEED_CENTIDPS;
        if(WHEEL_TEST_RAMP_MS) {
            uint32_t elapsed=HAL_GetTick()-wheel_test_started;
            if(elapsed<WHEEL_TEST_RAMP_MS) speed=(int32_t)((int64_t)speed*elapsed/WHEEL_TEST_RAMP_MS);
        }
    for(unsigned j=0;j<4U;++j)bytes[4U+j]=(uint32_t)speed>>(8U*j);
    if (!wheel_test_send(id,bytes)) {wheel_test_stop(4);return;}
    wheel_test_speed_sent=true;
    }
    for(unsigned j=0;j<8U;++j)bytes[j]=0;
    bytes[0]=0x9C;
    if (!wheel_test_send(0x141,bytes) || !wheel_test_send(0x143,bytes)) wheel_test_stop(4);
}

/* Reversible RAM-only probe. No enable/motion/ROM command in this path. */
volatile uint8_t wheel_pid_probe_state, wheel_pid_probe_reason;
volatile uint8_t wheel_pid_restore_required;
volatile uint8_t wheel_pid_before[8], wheel_pid_trial[8], wheel_pid_restored[8];
static bool wheel_pid_probe_consumed;

static bool wheel_pid_read(uint8_t out[8])
{
    uint8_t request[8]={0x30};
    uint32_t before=wheel_compat_pid_count[WHEEL_TEST_INDEX],start=HAL_GetTick();
    if(!wheel_test_send(0x140U+WHEEL_TEST_MOTOR_ID,request))return false;
    while(wheel_compat_pid_count[WHEEL_TEST_INDEX]==before){
        if((uint32_t)(HAL_GetTick()-start)>150U)return false;
        osDelay(1);
    }
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    for(unsigned j=0;j<8U;++j)out[j]=wheel_compat_pid_raw[WHEEL_TEST_INDEX][j];
    __set_PRIMASK(irq);
    return out[0]==0x30 && out[1]==0;
}

static bool wheel_pid_equal(const uint8_t a[8],const uint8_t b[8])
{
    for(unsigned j=1;j<8U;++j)if(a[j]!=b[j])return false;
    return true;
}

static void wheel_pid_probe_tick(void)
{
    const RC_ctrl_t *rc=get_remote_control_point();
    if(wheel_pid_probe_consumed){wheel_status_tick();return;}
    if(!remote_control_is_online()){wheel_status_tick();return;}
    if(rc->rc.s[1]==1U){wheel_pid_probe_state=1;wheel_status_tick();return;}
    if(wheel_pid_probe_state!=1U || rc->rc.s[1]!=3U){wheel_status_tick();return;}
    for(unsigned i=0;i<2U;++i){
        if(!wheel_feedback_count[i] || (uint32_t)(HAL_GetTick()-wheel_feedback_tick[i])>100U ||
            motor_chassis[i].speed_rpm>3 || motor_chassis[i].speed_rpm<-3){wheel_status_tick();return;}
    }
    wheel_pid_probe_consumed=true;
    wheel_pid_probe_state=2;
    uint8_t off[8]={0x80},base[8],trial[8],observed[8];
    const uint8_t expected[8]={0x30,0,100,100,50,40,50,50};
    if(!wheel_test_send(0x141,off) || !wheel_test_send(0x143,off)) {wheel_pid_probe_reason=4;goto done;}
    if(!wheel_pid_read(base)){wheel_pid_probe_reason=7;goto done;}
    for(unsigned j=0;j<8U;++j)wheel_pid_before[j]=base[j];
    if(!wheel_pid_equal(base,expected)){wheel_pid_probe_reason=8;goto done;}
    if(!remote_control_is_online() || rc->rc.s[1]!=3U){wheel_pid_probe_reason=1;goto done;}
    for(unsigned j=0;j<8U;++j)trial[j]=base[j];
    trial[0]=0x31;trial[4]=WHEEL_PID_TRIAL_KP;trial[5]=WHEEL_PID_TRIAL_KI;
    wheel_pid_probe_state=3;
    /* Mark BEFORE sending: a failed ACK does not prove the write was not received. */
    wheel_pid_restore_required=1;
    if(!wheel_test_send(0x140U+WHEEL_TEST_MOTOR_ID,trial))wheel_pid_probe_reason=4;
    else if(!wheel_pid_read(observed))wheel_pid_probe_reason=7;
    else {
        for(unsigned j=0;j<8U;++j)wheel_pid_trial[j]=observed[j];
        if(!wheel_pid_equal(observed,trial))wheel_pid_probe_reason=9;
    }
    if(!remote_control_is_online() || rc->rc.s[1]!=3U)wheel_pid_probe_reason=1;
    wheel_pid_probe_state=4;
    base[0]=0x31;
    for(unsigned attempt=0;attempt<3U;++attempt){
        bool sent=wheel_test_send(0x140U+WHEEL_TEST_MOTOR_ID,base);
        bool read=wheel_pid_read(observed);
        if(read){for(unsigned j=0;j<8U;++j)wheel_pid_restored[j]=observed[j];}
        if(sent && read && wheel_pid_equal(observed,base)){
            wheel_pid_restore_required=0;break;
        }
    }
    if(wheel_pid_restore_required)wheel_pid_probe_reason=10;
done:;
    /* Always leave both closed, even on lost RC or a failed write/read. */
    bool close_left=wheel_test_send(0x141,off);
    bool close_right=wheel_test_send(0x143,off);
    if(!close_left || !close_right)wheel_pid_probe_reason=4;
    wheel_pid_probe_state=5;
    wheel_trace_frozen=1;
}

static bool wheel_pid_apply_for_drive(void)
{
    uint8_t base[8],trial[8],observed[8];
    const uint8_t expected[8]={0x30,0,100,100,50,40,50,50};
    wheel_pid_probe_state=2;
    if(!wheel_pid_read(base)){wheel_pid_probe_reason=7;return false;}
    for(unsigned j=0;j<8U;++j)wheel_pid_before[j]=base[j];
    if(!wheel_pid_equal(base,expected)){wheel_pid_probe_reason=8;return false;}
    if(!remote_control_is_online() || get_remote_control_point()->rc.s[1]!=3U){wheel_pid_probe_reason=1;return false;}
    for(unsigned j=0;j<8U;++j)trial[j]=base[j];
    trial[0]=0x31;trial[4]=WHEEL_PID_TRIAL_KP;trial[5]=WHEEL_PID_TRIAL_KI;
    wheel_pid_restore_required=1;
    wheel_pid_probe_state=3;
    if(!wheel_test_send(0x140U+WHEEL_TEST_MOTOR_ID,trial)){wheel_pid_probe_reason=4;return false;}
    if(!wheel_pid_read(observed)){wheel_pid_probe_reason=7;return false;}
    for(unsigned j=0;j<8U;++j)wheel_pid_trial[j]=observed[j];
    if(!wheel_pid_equal(observed,trial)){wheel_pid_probe_reason=9;return false;}
    return true;
}

static bool wheel_pid_restore_after_drive(void)
{
    if(!wheel_pid_restore_required)return true;
    uint8_t base[8],observed[8];
    for(unsigned j=0;j<8U;++j)base[j]=wheel_pid_before[j];
    base[0]=0x31;
    wheel_pid_probe_state=4;
    for(unsigned attempt=0;attempt<3U;++attempt){
        bool sent=wheel_test_send(0x140U+WHEEL_TEST_MOTOR_ID,base);
        bool read=wheel_pid_read(observed);
        if(read){for(unsigned j=0;j<8U;++j)wheel_pid_restored[j]=observed[j];}
        if(sent && read && wheel_pid_equal(observed,base)){
            wheel_pid_restore_required=0;
            wheel_pid_probe_state=5;
            return true;
        }
    }
    wheel_pid_probe_state=5;
    wheel_pid_probe_reason=10;
    return false;
}

/* Closed-state acceleration RAM write/read/restore verification. */
volatile uint8_t wheel_accel_probe_state, wheel_accel_probe_reason;
volatile uint8_t wheel_accel_restore_required;
volatile uint8_t wheel_accel_before[8], wheel_accel_trial[8], wheel_accel_restored[8];
static bool wheel_accel_probe_consumed;

static bool wheel_accel_read(uint8_t out[8])
{
    uint8_t request[8]={0x33};
    uint32_t before=wheel_acceleration_count[0],start=HAL_GetTick();
    if(!wheel_test_send(0x141,request))return false;
    while(wheel_acceleration_count[0]==before){
        if((uint32_t)(HAL_GetTick()-start)>150U)return false;
        osDelay(1);
    }
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    for(unsigned j=0;j<8U;++j)out[j]=wheel_acceleration_raw[0][j];
    __set_PRIMASK(irq);
    return out[0]==0x33 && out[1]==0 && out[2]==0 && out[3]==0;
}

static void wheel_accel_probe_tick(void)
{
    const RC_ctrl_t *rc=get_remote_control_point();
    if(wheel_accel_probe_consumed){wheel_status_tick();return;}
    if(!remote_control_is_online()){wheel_status_tick();return;}
    if(rc->rc.s[1]==1U){wheel_accel_probe_state=1;wheel_status_tick();return;}
    if(wheel_accel_probe_state!=1U || rc->rc.s[1]!=3U){wheel_status_tick();return;}
    for(unsigned i=0;i<2U;++i){
        if(!wheel_feedback_count[i] || (uint32_t)(HAL_GetTick()-wheel_feedback_tick[i])>100U ||
            motor_chassis[i].speed_rpm>3 || motor_chassis[i].speed_rpm<-3){wheel_status_tick();return;}
    }
    wheel_accel_probe_consumed=true;
    wheel_accel_probe_state=2;
    uint8_t off[8]={0x80},base[8],trial[8],observed[8];
    const uint8_t expected[8]={0x33,0,0,0,0,0,0,0};
    if(!wheel_test_send(0x141,off) || !wheel_test_send(0x143,off)){wheel_accel_probe_reason=4;goto done;}
    if(!wheel_accel_read(base)){wheel_accel_probe_reason=7;goto done;}
    for(unsigned j=0;j<8U;++j)wheel_accel_before[j]=base[j];
    if(!wheel_pid_equal(base,expected)){wheel_accel_probe_reason=8;goto done;}
    if(!remote_control_is_online() || rc->rc.s[1]!=3U){wheel_accel_probe_reason=1;goto done;}
    for(unsigned j=0;j<8U;++j)trial[j]=base[j];
    trial[0]=0x34;trial[4]=60;
    wheel_accel_probe_state=3;
    wheel_accel_restore_required=1;
    if(!wheel_test_send(0x141,trial))wheel_accel_probe_reason=4;
    else if(!wheel_accel_read(observed))wheel_accel_probe_reason=7;
    else {
        for(unsigned j=0;j<8U;++j)wheel_accel_trial[j]=observed[j];
        if(!wheel_pid_equal(observed,trial))wheel_accel_probe_reason=9;
    }
    if(!remote_control_is_online() || rc->rc.s[1]!=3U)wheel_accel_probe_reason=1;
    wheel_accel_probe_state=4;
    base[0]=0x34;
    for(unsigned attempt=0;attempt<3U;++attempt){
        bool sent=wheel_test_send(0x141,base);
        bool read=wheel_accel_read(observed);
        if(read){for(unsigned j=0;j<8U;++j)wheel_accel_restored[j]=observed[j];}
        if(sent && read && wheel_pid_equal(observed,base)){
            wheel_accel_restore_required=0;break;
        }
    }
    if(wheel_accel_restore_required)wheel_accel_probe_reason=10;
done:;
    bool close_left=wheel_test_send(0x141,off);
    bool close_right=wheel_test_send(0x143,off);
    if(!close_left || !close_right)wheel_accel_probe_reason=4;
    wheel_accel_probe_state=5;
    wheel_trace_frozen=1;
}

static bool wheel_accel_apply_for_drive(void)
{
    uint8_t base[8],trial[8],observed[8];
    const uint8_t expected[8]={0x33,0,0,0,0,0,0,0};
    wheel_accel_probe_state=2;
    if(!wheel_accel_read(base)){wheel_accel_probe_reason=7;return false;}
    for(unsigned j=0;j<8U;++j)wheel_accel_before[j]=base[j];
    if(!wheel_pid_equal(base,expected)){wheel_accel_probe_reason=8;return false;}
    if(!remote_control_is_online() || get_remote_control_point()->rc.s[1]!=3U){wheel_accel_probe_reason=1;return false;}
    for(unsigned j=0;j<8U;++j)trial[j]=base[j];
    trial[0]=0x34;trial[4]=60;
    wheel_accel_restore_required=1;
    wheel_accel_probe_state=3;
    if(!wheel_test_send(0x141,trial)){wheel_accel_probe_reason=4;return false;}
    if(!wheel_accel_read(observed)){wheel_accel_probe_reason=7;return false;}
    for(unsigned j=0;j<8U;++j)wheel_accel_trial[j]=observed[j];
    if(!wheel_pid_equal(observed,trial)){wheel_accel_probe_reason=9;return false;}
    return true;
}

static bool wheel_accel_restore_after_drive(void)
{
    if(!wheel_accel_restore_required)return true;
    uint8_t base[8],observed[8];
    for(unsigned j=0;j<8U;++j)base[j]=wheel_accel_before[j];
    base[0]=0x34;
    wheel_accel_probe_state=4;
    for(unsigned attempt=0;attempt<3U;++attempt){
        bool sent=wheel_test_send(0x141,base);
        bool read=wheel_accel_read(observed);
        if(read){for(unsigned j=0;j<8U;++j)wheel_accel_restored[j]=observed[j];}
        if(sent && read && wheel_pid_equal(observed,base)){
            wheel_accel_restore_required=0;
            wheel_accel_probe_state=5;
            return true;
        }
    }
    wheel_accel_probe_state=5;
    wheel_accel_probe_reason=10;
    return false;
}

/* Dual-wheel bench path: separate snapshots and rollback flags for each motor. */
volatile uint8_t wheel_dual_pid_before[2][8],wheel_dual_pid_trial[2][8],wheel_dual_pid_restored[2][8];
volatile uint8_t wheel_dual_restore_mask;
static bool wheel_dual_pid_read(unsigned i,uint8_t out[8])
{
    uint8_t request[8]={0x30};
    uint32_t before=wheel_compat_pid_count[i],started=HAL_GetTick();
    if(!wheel_test_send(i ? 0x143 : 0x141,request))return false;
    while(wheel_compat_pid_count[i]==before){
        if((uint32_t)(HAL_GetTick()-started)>150U)return false;
        osDelay(1);
    }
    uint32_t irq=__get_PRIMASK();__disable_irq();
    for(unsigned j=0;j<8U;++j)out[j]=wheel_compat_pid_raw[i][j];
    __set_PRIMASK(irq);
    return out[0]==0x30 && out[1]==0;
}
static bool wheel_dual_pid_apply(void)
{
    const uint8_t expected[8]={0x30,0,100,100,50,40,50,50};
    uint8_t raw[8],trial[8];
    for(unsigned i=0;i<2U;++i){
        if(!wheel_dual_pid_read(i,raw) || !wheel_pid_equal(raw,expected))return false;
        for(unsigned j=0;j<8U;++j)wheel_dual_pid_before[i][j]=raw[j];
    }
    for(unsigned i=0;i<2U;++i){
        if(!remote_control_is_online() || get_remote_control_point()->rc.s[1]!=3U)return false;
        for(unsigned j=0;j<8U;++j)trial[j]=wheel_dual_pid_before[i][j];
        trial[0]=0x31;trial[4]=WHEEL_PID_TRIAL_KP;trial[5]=WHEEL_PID_TRIAL_KI;
        wheel_dual_restore_mask|=1U<<i; /* An ACK failure may still have applied the write. */
        if(!wheel_test_send(i ? 0x143 : 0x141,trial) || !wheel_dual_pid_read(i,raw))return false;
        for(unsigned j=0;j<8U;++j)wheel_dual_pid_trial[i][j]=raw[j];
        if(!wheel_pid_equal(raw,trial))return false;
    }
    return true;
}
static bool wheel_dual_pid_restore(void)
{
    uint8_t base[8],raw[8];
    for(unsigned i=0;i<2U;++i){
        if(!(wheel_dual_restore_mask & (1U<<i)))continue;
        for(unsigned j=0;j<8U;++j)base[j]=wheel_dual_pid_before[i][j];
        base[0]=0x31;
        for(unsigned attempt=0;attempt<3U;++attempt){
            bool sent=wheel_test_send(i ? 0x143 : 0x141,base);
            bool read=wheel_dual_pid_read(i,raw);
            if(read)for(unsigned j=0;j<8U;++j)wheel_dual_pid_restored[i][j]=raw[j];
            if(sent && read && wheel_pid_equal(raw,base)){wheel_dual_restore_mask&=~(1U<<i);break;}
        }
    }
    return wheel_dual_restore_mask==0;
}
bool wheel_basic_speed_prepare(void)
{
    bool a=send_9025motor_off_command(1),b=send_9025motor_off_command(3);
    if(!a || !b)return false;
    if(wheel_dual_restore_mask && !wheel_dual_pid_restore())return false;
    return wheel_dual_pid_apply();
}
bool wheel_basic_speed_restore(void){return wheel_dual_pid_restore();}

#if WHEEL_BALANCE_BENCH
extern volatile uint32_t INS_sample_tick, INS_sample_count;
volatile float wheel_bench_reference, wheel_bench_error_deg, wheel_bench_rate_dps, wheel_bench_output;
volatile float wheel_bench_trace[128][4]; /* pitch deg, error deg, rate dps, raw output */
volatile uint32_t wheel_bench_trace_tick[128], wheel_bench_trace_count;
volatile uint8_t wheel_bench_waiting;
static uint32_t wheel_bench_wait_started;
/* Latched at failed validation: 1 no sample, 2 stale, 3 nonfinite,
 * 4 relative pitch, 5 absolute roll, 6 waiting for tilt timed out, 7 ground start pitch out of range.
 * Data: relative pitch deg, roll deg, pitch rate dps, sample age ms, pitch deg.
 */
volatile uint8_t wheel_bench_fault;
volatile float wheel_bench_fault_data[5];
volatile uint32_t wheel_bench_fault_tick;
static bool wheel_balance_compute(float *output)
{
    const float *angles=get_INS_angle_point();
    const float *gyro=get_gyro_data_point();
    float pitch=angles[1], roll=angles[2], rate=gyro[1];
    uint32_t now=HAL_GetTick();
    uint32_t age=now-INS_sample_tick;
    float error=(pitch-wheel_bench_reference)*57.295779513f;
    uint8_t fault=0;
    if(!INS_sample_count)fault=1;
    else if(age>WHEEL_BENCH_IMU_TIMEOUT_MS)fault=2;
    else if(!isfinite(pitch) || !isfinite(roll) || !isfinite(rate))fault=3;
    else if(fabsf(error)>WHEEL_BENCH_MAX_TILT_DEG)fault=4;
    else if(fabsf(roll*57.295779513f)>WHEEL_BENCH_MAX_ROLL_DEG)fault=5;
    if(fault){
        *output=0;wheel_bench_fault=fault;wheel_bench_fault_tick=now;
        wheel_bench_fault_data[0]=error;wheel_bench_fault_data[1]=roll*57.295779513f;
        wheel_bench_fault_data[2]=rate*57.295779513f;wheel_bench_fault_data[3]=(float)age;
        wheel_bench_fault_data[4]=pitch*57.295779513f;
        return false;
    }
    float u=-WHEEL_BENCH_KP*error-WHEEL_BENCH_KD*rate*57.295779513f;
    if(u>WHEEL_BENCH_MAX_RAW)u=WHEEL_BENCH_MAX_RAW;
    if(u<-WHEEL_BENCH_MAX_RAW)u=-WHEEL_BENCH_MAX_RAW;
    wheel_bench_error_deg=error;wheel_bench_rate_dps=rate*57.295779513f;
    *output=u;return true;
}
static bool wheel_balance_prepare(void)
{
    float u;
    wheel_bench_reference=get_INS_angle_point()[1];
#if WHEEL_GROUND_BENCH
    if(!isfinite(wheel_bench_reference) || fabsf(wheel_bench_reference*57.295779513f)>WHEEL_GROUND_START_MAX_PITCH_DEG){
        wheel_bench_fault=7;wheel_bench_fault_tick=HAL_GetTick();
        wheel_bench_fault_data[4]=wheel_bench_reference*57.295779513f;
        return false;
    }
#endif
    if(!wheel_balance_compute(&u) || fabsf(wheel_bench_rate_dps)>5.0f)return false;
    wheel_bench_trace_count=0;wheel_bench_output=0;wheel_bench_fault=0;
    return true;
}
#endif
static bool wheel_dual_speed_send(void)
{
    uint32_t elapsed=HAL_GetTick()-wheel_test_started;
    int32_t speed=WHEEL_TEST_SPEED_CENTIDPS;
    if(elapsed<WHEEL_TEST_RAMP_MS)speed=(int32_t)((int64_t)speed*elapsed/WHEEL_TEST_RAMP_MS);
    float bench_output=0.0f;
#if WHEEL_BALANCE_BENCH
    if(!wheel_balance_compute(&bench_output))return false;
    if(elapsed<WHEEL_TEST_RAMP_MS)bench_output*=((float)elapsed/WHEEL_TEST_RAMP_MS);
    wheel_bench_output=bench_output;
    uint32_t slot=wheel_bench_trace_count;
    if(slot<128U){
        wheel_bench_trace[slot][0]=get_INS_angle_point()[1]*57.295779513f;
        wheel_bench_trace[slot][1]=wheel_bench_error_deg;
        wheel_bench_trace[slot][2]=wheel_bench_rate_dps;
        wheel_bench_trace[slot][3]=bench_output;
        wheel_bench_trace_tick[slot]=HAL_GetTick();wheel_bench_trace_count=slot+1U;
    }
#endif
    for(unsigned i=0;i<2U;++i){
        uint8_t bytes[8]={0};
        if(WHEEL_TORQUE_TEST){
            int32_t torque=WHEEL_TEST_TORQUE_RAW;
            if(elapsed<WHEEL_TEST_RAMP_MS)torque=(int32_t)((int64_t)torque*elapsed/WHEEL_TEST_RAMP_MS);
            if(WHEEL_BALANCE_BENCH)torque=(int32_t)bench_output;
            int16_t target=(int16_t)(i ? -torque : torque);
            bytes[0]=0xA1;bytes[4]=(uint8_t)target;bytes[5]=(uint8_t)((uint16_t)target>>8);
        }else{
            bytes[0]=0xA2;bytes[2]=WHEEL_TEST_IQ_LIMIT & 0xFF;bytes[3]=(WHEEL_TEST_IQ_LIMIT>>8)&0xFF;
            int32_t target=i ? -speed : speed;
            for(unsigned j=0;j<4U;++j)bytes[4U+j]=(uint32_t)target>>(8U*j);
        }
        if(!wheel_test_send(i ? 0x143 : 0x141,bytes))return false;
    }
    return true;
}
extern bool leg_wheel_bench_ready(void);
static void wheel_dual_drive_tick(void)
{
    const RC_ctrl_t *rc=get_remote_control_point();
    uint32_t now=HAL_GetTick();
#if WHEEL_BALANCE_BENCH
    if(wheel_test_state!=2U && (!remote_control_is_online() || rc->rc.s[1]!=3U))wheel_bench_waiting=0;
#endif
    if(wheel_test_state==2U){
#if WHEEL_BALANCE_BENCH
        float checked_output;
        if(!wheel_balance_compute(&checked_output)){wheel_test_stop(11);return;}
#endif
        if(DM_WHEEL_JOINT_TEST && !leg_wheel_bench_ready()){wheel_test_stop(8);return;}
        if(wheel_test_speed_latch){wheel_test_stop(3);return;}
        if(wheel_test_travel_latch){wheel_test_stop(6);return;}
        if(!remote_control_is_online()){wheel_test_stop(1);return;}
        if(rc->rc.s[1]!=3U){wheel_test_stop(5);return;}
        if((uint32_t)(now-wheel_test_started)>=WHEEL_TEST_DURATION_MS){wheel_test_stop(0);return;}
        for(unsigned i=0;i<2U;++i){
            if(!wheel_feedback_count[i] || (uint32_t)(now-wheel_feedback_tick[i])>100U){wheel_test_stop(2);return;}
            int32_t speed=motor_chassis[i].speed_rpm;
            if(speed>WHEEL_TEST_MAX_SPEED_DPS || speed<-WHEEL_TEST_MAX_SPEED_DPS){wheel_test_stop(3);return;}
        }
    }else{
        if(remote_control_is_online() && rc->rc.s[1]==1U && !wheel_test_consumed)wheel_test_state=1;
        if(wheel_test_state!=1U || !remote_control_is_online() || rc->rc.s[1]!=3U){wheel_status_tick();return;}
        for(unsigned i=0;i<2U;++i){
            if(!wheel_feedback_count[i] || (uint32_t)(now-wheel_feedback_tick[i])>100U ||
               motor_chassis[i].speed_rpm>3 || motor_chassis[i].speed_rpm<-3){wheel_status_tick();return;}
        }
        if(DM_WHEEL_JOINT_TEST && !leg_wheel_bench_ready()){
#if WHEEL_BALANCE_BENCH
            if(wheel_bench_waiting){
                wheel_test_consumed=true;wheel_test_started=wheel_bench_wait_started;
                wheel_bench_waiting=0;wheel_test_stop(8);return;
            }
#endif
            wheel_status_tick();return;
        }
#if WHEEL_BALANCE_BENCH
        if(!wheel_bench_waiting){
            if(!wheel_balance_prepare()){wheel_status_tick();return;}
#if !WHEEL_GROUND_BENCH
            wheel_bench_waiting=1;wheel_bench_wait_started=now;
            wheel_status_tick();return;
#endif
        }
#if !WHEEL_GROUND_BENCH
        float pending_output;
        bool wait_expired=(uint32_t)(now-wheel_bench_wait_started)>10000U;
        if(wait_expired || !wheel_balance_compute(&pending_output)){
            if(wait_expired){wheel_bench_fault=6;wheel_bench_fault_tick=now;}
            wheel_test_consumed=true;wheel_test_started=wheel_bench_wait_started;
            wheel_bench_waiting=0;wheel_test_stop(11);return;
        }
        if(fabsf(wheel_bench_error_deg)<1.0f){wheel_status_tick();return;}
        wheel_bench_waiting=0;
#endif /* !WHEEL_GROUND_BENCH */
#endif /* WHEEL_BALANCE_BENCH */
        wheel_test_consumed=true;wheel_test_started=now;wheel_tx_phase=1;
        uint8_t off[8]={0x80};
        bool a=wheel_test_send(0x141,off),b=wheel_test_send(0x143,off);
        if(!a || !b){wheel_test_stop(4);return;}
        wheel_tx_phase=2;
        if(!WHEEL_TORQUE_TEST && WHEEL_PID_TUNING_TEST && !wheel_dual_pid_apply()){wheel_test_stop(7);return;}
        if(!remote_control_is_online() || rc->rc.s[1]!=3U){wheel_test_stop(1);return;}
        if(DM_WHEEL_JOINT_TEST && !leg_wheel_bench_ready()){wheel_test_stop(8);return;}
        uint32_t irq=__get_PRIMASK();__disable_irq();
        wheel_test_speed_latch=wheel_test_travel_latch=0;wheel_test_travel_counts=0;
        for(unsigned i=0;i<2U;++i){
            wheel_test_start_encoder[i]=motor_chassis[i].ecd;
            wheel_dual_last_encoder[i]=motor_chassis[i].ecd;
            wheel_dual_travel_counts[i]=0;wheel_test_peak_speed[i]=0;
        }
        wheel_test_started=HAL_GetTick();wheel_test_state=2;
        wheel_tx_errors_at_start=wheel_monitor_tx_errors;wheel_tx_phase=3;
        __set_PRIMASK(irq);
        /* Stage zero on both before enable; stop both if either step fails. */
        uint8_t zero[8]={0xA2,0,WHEEL_TEST_IQ_LIMIT & 0xFF,(WHEEL_TEST_IQ_LIMIT>>8)&0xFF};
        if(WHEEL_TORQUE_TEST){zero[0]=0xA1;zero[2]=zero[3]=0;}
        if(!wheel_test_send(0x141,zero) || !wheel_test_send(0x143,zero)){wheel_test_stop(4);return;}
        uint8_t on[8]={0x88};
        if(!wheel_test_send(0x141,on) || !wheel_test_send(0x143,on)){wheel_test_stop(4);return;}
        wheel_test_last=HAL_GetTick();return;
    }
    if((uint32_t)(now-wheel_test_last)<20U)return;
    wheel_test_last=now;
    if(!wheel_dual_speed_send()){wheel_test_stop(4);return;}
    uint8_t query[8]={0x9C};
    bool a=wheel_test_send(0x141,query),b=wheel_test_send(0x143,query);
    if(!a || !b)wheel_test_stop(4);
}

void wheel_feedback_monitor_tick(void)
{
    if (WHEEL_ACCEL_RAM_PROBE) wheel_accel_probe_tick();
    else if (WHEEL_PID_RAM_PROBE) wheel_pid_probe_tick();
    else if (WHEEL_DRIVE_TEST && WHEEL_DUAL_TEST) wheel_dual_drive_tick();
    else if (WHEEL_DRIVE_TEST) wheel_drive_tick();
    else wheel_status_tick();
}

/* Read-only diagnostics during continuous control. Never send 0x80 here. */
void wheel_basic_status_poll(void)
{
    static uint32_t last;
    uint32_t now=HAL_GetTick();
    if((uint32_t)(now-last)<250U)return;
    last=now;
    uint8_t data[8]={0x9A};
    wheel_test_send(0x141,data);wheel_test_send(0x143,data);
}

void wheel_basic_trace_begin(void)
{
    uint32_t irq=__get_PRIMASK();__disable_irq();
    wheel_trace_frozen=0;wheel_trace_head=0;wheel_trace_count=0;
    __set_PRIMASK(irq);
}
void wheel_basic_trace_freeze(void){wheel_trace_frozen=1;}
