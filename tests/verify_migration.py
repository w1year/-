"""Host-side checks of the actual DM source and extracted CAN callback.
Run with Python; requires gcc. No hardware output is performed.
"""
from pathlib import Path
import shutil
import subprocess
import tempfile
import re
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1]
gcc = shutil.which('gcc') or 'D:/Dev-Cpp/MinGW64/bin/gcc.exe'

def load(p):
    b = p.read_bytes()
    try: return b.decode('utf-8-sig').replace('\r\n', '\n')
    except UnicodeDecodeError: return b.decode('gbk').replace('\r\n', '\n')

def function(t, signature):
    start = t.index(signature)
    begin = t.index('{', start)
    level, end = 1, begin + 1
    while level:
        if t[end] == '{': level += 1
        if t[end] == '}': level -= 1
        end += 1
    return t[start:end]

with tempfile.TemporaryDirectory(prefix='dm_verify_') as tmp:
    tmp = Path(tmp)
    (tmp/'can.h').write_text('''#ifndef MOCK_CAN_H
#define MOCK_CAN_H
#include <stdint.h>
typedef struct { uint32_t ESR,TSR; } MOCK_CAN_REGS;
extern MOCK_CAN_REGS mock_regs;
typedef struct { MOCK_CAN_REGS *Instance; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId, ExtId, IDE, RTR, DLC; } CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
typedef enum {HAL_OK, HAL_ERROR, HAL_BUSY} HAL_StatusTypeDef;
extern CAN_HandleTypeDef hcan1,hcan2;
#define CAN_ID_STD 0
#define CAN_ID_EXT 4
#define CAN_RTR_DATA 0
#define CAN_RX_FIFO0 0
#define CAN_TX_MAILBOX0 1U
#define CAN_TX_MAILBOX1 2U
#define CAN_FLAG_TXOK0 0x501U
#define CAN_FLAG_TXOK1 0x509U
#define CAN_FLAG_TXOK2 0x511U
extern unsigned mock_tx_ok;
#define __HAL_CAN_GET_FLAG(h,flag) ((void)(h),(void)(flag),mock_tx_ok)
uint32_t HAL_GetTick(void);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h,CAN_TxHeaderTypeDef *head,uint8_t *data,uint32_t *mailbox);
uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *h,uint32_t mailbox);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h,uint32_t mailbox);
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t x) { (void)x; }
#endif
''')
    (tmp/'cmsis_os.h').write_text('void osDelay(unsigned ms);\n')
    (tmp/'driver_test.c').write_text('''#include "dm_motor.h"
#include <assert.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
MOCK_CAN_REGS mock_regs;
CAN_HandleTypeDef hcan1={&mock_regs}, hcan2={&mock_regs};
typedef struct {uint32_t tick,esr,tsr,elapsed;uint16_t id;uint8_t opcode,mode,cause,special;uint16_t mailbox;uint8_t data[8];} ErrorRecord;
extern volatile ErrorRecord dm_tx_error_records[16];
extern volatile uint32_t dm_tx_error_head;
extern volatile uint8_t can1_tx_owner;
static uint32_t now, tx_id;
static uint8_t tx_data[8];
static int busy, error;
static unsigned pending, stuck, abort_calls;
unsigned mock_tx_ok=1;
uint32_t HAL_GetTick(void) {return now;}
void osDelay(unsigned ms) {now += ms;if(pending&&!stuck)--pending;}
uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef*h,uint32_t m) {(void)h;(void)m;return pending;}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*h,uint32_t m) {(void)h;(void)m;pending=0;++abort_calls;return HAL_OK;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h) {(void)h; return !busy;}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h,CAN_TxHeaderTypeDef *head,uint8_t *data,uint32_t *m) {
 (void)h;(void)m; if(error) return HAL_ERROR;
 assert(head->IDE == CAN_ID_STD && head->DLC == 8);
 *m=CAN_TX_MAILBOX0;tx_id=head->StdId; memcpy(tx_data,data,8); return HAL_OK;
}
int main(void) {
 dm_feedback_t f; float pos,speed;
 assert(!dm_feedback_ready(false));
 for(unsigned i=0;i<4;i++) {
   uint8_t d[8]={(uint8_t)(0x10+i+1),0x80,0,0x80,0,0,40,41};
   assert(dm_receive(dm_joint_config[i].feedback_id,d));
   assert(dm_feedback_read(i,&f));
   assert(fabsf(f.position)<0.001f && f.state==1 && f.mos_temperature==40);
   assert(dm_position(i,0.5f));
   assert(tx_id==0x101+i);
   memcpy(&pos,tx_data,4);memcpy(&speed,tx_data+4,4);
   assert(fabsf(pos-(dm_joint_config[i].zero+dm_joint_config[i].direction*0.5f))<1e-6f && speed==DM_SPEED_LIMIT_RAD_S);
   assert(fabsf(dm_joint_position(i,pos)-0.5f)<1e-6f);
 }
 assert(dm_feedback_ready(true));
 assert(!dm_position(4,0.5f)); assert(!dm_position(0,NAN));
 for(unsigned i=0;i<4;i++) {
   assert(dm_position(i,-0.4f));memcpy(&pos,tx_data,4);
   assert(fabsf(dm_joint_position(i,pos)+0.4f)<1e-6f);
   assert(dm_position(i,DM_JOINT_MIN_RAD));
   assert(!dm_position(i,DM_JOINT_MIN_RAD-0.001f));
   assert(dm_position(i,DM_JOINT_MAX_RAD));
   assert(!dm_position(i,DM_JOINT_MAX_RAD+0.001f));
 }
 assert(!dm_position(0,-0.6f)); assert(!dm_position(0,2.0f));
 assert(dm_special(0,0xFD) && tx_id==0x101 && tx_data[7]==0xFD);
 uint8_t param[8]={1,0,0x33,21,0,0,0,0};
 assert(!dm_receive(dm_joint_config[0].feedback_id,param));
 uint8_t d[8]={0x81,0x80,0,0x80,0,0,40,41};
 assert(!dm_receive(0x555,d)); assert(dm_receive(dm_joint_config[0].feedback_id,d));
 assert(!dm_feedback_ready(false));
 d[0]=0x11;assert(dm_receive(dm_joint_config[0].feedback_id,d));
 now=DM_FEEDBACK_TIMEOUT_MS+1;assert(!dm_feedback_ready(true));
 busy=1;uint32_t start=now;assert(!dm_position(0,0.5f));
 assert(now-start>=DM_TX_TIMEOUT_MS && dm_tx_errors==1);
 busy=0;error=1;assert(!dm_position(0,0.5f));assert(dm_tx_errors==2);
 error=0;pending=2;start=now;assert(dm_position(0,0.5f));assert(now-start==2);
 mock_tx_ok=0;assert(!dm_position(0,0.5f));assert(dm_tx_errors==3);
 mock_tx_ok=1;pending=10;stuck=1;assert(!dm_position(0,0.5f));assert(abort_calls==1 && dm_tx_errors==4);
 assert(dm_tx_error_head==4 && dm_tx_error_records[0].cause==3 && dm_tx_error_records[1].cause==3);
 assert(dm_tx_error_records[2].cause==2 && dm_tx_error_records[3].cause==1);
 assert(dm_tx_error_records[3].id==0x100U+dm_joint_config[0].id && dm_tx_error_records[3].mode==0);
 assert(dm_tx_error_records[3].tick==now && dm_tx_error_records[3].elapsed>=DM_TX_TIMEOUT_MS);
 assert(can1_tx_owner==0);assert(can1_tx_acquire(2));
 assert(!dm_position(0,0.5f) && dm_tx_error_records[4].cause==4 && can1_tx_owner==2);
 can1_tx_release(2);assert(can1_tx_owner==0);
 puts("PASS: DM packing, four IDs, feedback, fault, bounds, timeout, TX failures");
}
''')
    exe = tmp/'driver_test.exe'
    subprocess.run([gcc,'-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DDM_WHEEL_JOINT_TEST=0','-std=c99','-Wall','-Wextra','-Werror','-DDM_FEEDBACK_ONLY=0',
                    '-I'+str(tmp),'-I'+str(root/'application'),
                    str(root/'application/dm_motor.c'),str(tmp/'driver_test.c'),
                    '-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)

    support = (tmp/'driver_test.c').read_text().split('int main(void)')[0]
    monitor_main = '''int main(void) {
 assert(DM_FEEDBACK_ONLY==1);
 for(unsigned i=0;i<4;i++) {
   assert(!dm_position(i,0.5f));
   assert(!dm_special(i,0xFC));
   assert(!dm_special(i,0xFE));
   assert(dm_special(i,0xFD));
   assert(tx_id==0x101+i && tx_data[7]==0xFD);
   uint8_t d[8]={(uint8_t)(i+1),0x80,0,0x80,0,0,30,31};
   assert(dm_receive(dm_joint_config[i].feedback_id,d));
 }
 assert(dm_feedback_ready(false));
 assert(!dm_feedback_ready(true));
 assert(dm_tx_errors==0);
 puts("PASS: feedback-only permits disable polling, blocks enable/zero/position");
}
'''
    (tmp/'monitor_test.c').write_text(support+monitor_main)
    exe = tmp/'monitor_test.exe'
    subprocess.run([gcc,'-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DDM_WHEEL_JOINT_TEST=0','-std=c99','-Wall','-Wextra','-Werror','-DDM_FEEDBACK_ONLY=1',
                    '-I'+str(tmp),'-I'+str(root/'application'),
                    str(root/'application/dm_motor.c'),str(tmp/'monitor_test.c'),
                    '-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)

    can = load(root/'application/CAN_receive.c')
    # Locate the real callback after the legacy commented-out example.
    can = can[can.index('CAN_RxHeaderTypeDef rx_header;\nvoid'):] if 'CAN_RxHeaderTypeDef rx_header;\nvoid' in can else can
    callback = function(can,'void HAL_CAN_RxFifo0MsgPendingCallback')
    (tmp/'can_test.c').write_text('''#include "can.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
typedef struct {int speed;} motor_measure_t;
CAN_HandleTypeDef hcan1,hcan2;
motor_measure_t motor_chassis[2],gimbal_motor_chassis[8];
uint16_t data[8];
uint32_t wheel_feedback_count[2],wheel_feedback_tick[2];
uint32_t HAL_GetTick(void){return 42;}
enum {CAN_YAW_MOTOR_ID=0x205,CAN_PIT_MOTOR_ID=0x206,CAN_TRIGGER_MOTOR_ID=0x207,CAN_3508_M1_ID=0x201};
static int next,count,dm_count,gimbal_count;
static CAN_RxHeaderTypeDef frames[4];static uint8_t payload[4][8];
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef*h,int fifo){(void)h;(void)fifo;return count-next;}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*h,int f,CAN_RxHeaderTypeDef*out,uint8_t*b){
 (void)h;(void)f;assert(next<count);*out=frames[next];memcpy(b,payload[next++],8);return HAL_OK;}
void wheel_trace_record(uint8_t d,uint16_t id,uint8_t n,const uint8_t*b){(void)d;(void)id;(void)n;(void)b;}
void wheel_test_observe(unsigned i,const uint8_t*b){(void)i;(void)b;}
void wheel_diag_receive(unsigned i,const uint8_t*b){(void)i;(void)b;}
void get_9025motor_measure(motor_measure_t*m,uint8_t*b){m->speed=b[4];}
void dm_receive(uint16_t id,uint8_t*b){(void)id;(void)b;dm_count++;}
void NX_stm(motor_measure_t*m,uint8_t*b){(void)m;(void)b;gimbal_count++;}
void get_motor_measure(motor_measure_t*m,uint8_t*b){(void)m;(void)b;gimbal_count++;}
''' + callback + '''
int main(void){
 count=3;frames[0]=(CAN_RxHeaderTypeDef){.StdId=0x141,.DLC=8};
 frames[1]=(CAN_RxHeaderTypeDef){.StdId=0x143,.DLC=8};
 frames[2]=(CAN_RxHeaderTypeDef){.StdId=0,.DLC=8};
 payload[0][0]=payload[1][0]=0xA1;payload[0][4]=11;payload[1][4]=22;
 HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
 assert(next==3 && motor_chassis[0].speed==11 && motor_chassis[1].speed==22 && dm_count==1);
 next=0;count=1;frames[0].DLC=4;HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);assert(dm_count==1);
 next=0;frames[0].DLC=8;frames[0].StdId=0x205;HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);assert(gimbal_count==1);
 puts("PASS: CAN FIFO drain, independent wheels, DM routing, DLC, CAN2 routing");
}
''')
    exe = tmp/'can_test.exe'
    subprocess.run([gcc,'-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DDM_WHEEL_JOINT_TEST=0','-std=c99','-Wall','-Wextra','-Werror','-I'+str(tmp),
                    str(tmp/'can_test.c'),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)

    monitor = function(load(root/'application/CAN_receive.c'),'static void wheel_status_tick')
    (tmp/'wheel_monitor_test.c').write_text('''#include "can.h"
#include <stdbool.h>
#include <assert.h>
#include <stdio.h>
CAN_HandleTypeDef hcan1;
uint32_t wheel_monitor_tx_errors;
static uint32_t now, sent, free_slots=1;
uint32_t HAL_GetTick(void){return now;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef*h){(void)h;return free_slots;}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*h,CAN_TxHeaderTypeDef*t,uint8_t*b,uint32_t*m){
 (void)h;(void)m;
 assert(t->StdId==((sent%2)?0x143:0x141) && t->DLC==8);
 const uint8_t op[10]={0x80,0x9C,0x9A,0xC0,0xC0,0xC0,0x40,0x40,0x30,0x33};
 const uint8_t param[10]={0,0,0,0x0B,0x20,0x26,0xA4,0x05,0,0};
 unsigned group=(sent/2)%10;
 assert(b[0]==op[group] && b[1]==param[group]);
 assert(b[2]==(group==7?0xE2:0));
 for(unsigned i=3;i<8;i++)assert(b[i]==0);
 sent++;return HAL_OK;
}
static bool wheel_test_send(uint16_t id,uint8_t*b){
 if(!free_slots){wheel_monitor_tx_errors++;return false;}
 CAN_TxHeaderTypeDef h={.StdId=id,.DLC=8};uint32_t m;
 return HAL_CAN_AddTxMessage(&hcan1,&h,b,&m)==HAL_OK;
}
'''+monitor+'''
int main(void){
 for(now=0;now<=400;now++)wheel_status_tick();
 assert(sent==20 && wheel_monitor_tx_errors==0);
 free_slots=0;now=420;wheel_status_tick();assert(sent==20 && wheel_monitor_tx_errors==1);
 free_slots=1;now=440;wheel_status_tick();assert(sent==21);
 puts("PASS: wheel diagnostic sends only close/read opcodes and parameter IDs, both motors, pacing and TX retry");
}
''',encoding='utf-8')
    exe=tmp/'wheel_monitor_test.exe'
    subprocess.run([gcc,'-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DDM_WHEEL_JOINT_TEST=0','-std=c99','-Wall','-Wextra','-Werror','-I'+str(tmp),str(tmp/'wheel_monitor_test.c'),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)

    # Syntax-check the actual leg task with host HAL/RTOS declarations.
    leg_h = load(root/'application/Leg_control_task.h')
    types = leg_h[leg_h.index('typedef struct'):leg_h.index('}  leg_move_t;')+len('}  leg_move_t;')]
    mi_h = load(root/'application/CyberGear.h')
    mi = mi_h[mi_h.index('typedef struct{'):mi_h.index('}MI_Motor;')+len('}MI_Motor;')]
    macros = '\n'.join(line for line in leg_h.splitlines() if line.startswith('#define ') and 'LEG_CONTROL_TASK_H' not in line)
    source = load(root/'application/Leg_control_task.c')
    source = re.sub(r'^#include .*$', '', source, flags=re.M)
    preamble = '''#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <stddef.h>
#include "dm_motor.h"
typedef float fp32;
typedef uint32_t TickType_t;
typedef struct {struct {int16_t ch[5];uint8_t s[2];} rc;} RC_ctrl_t;
typedef struct {int speed_rpm;} motor_measure_t;
#define portTICK_PERIOD_MS 1
#define pdMS_TO_TICKS(x) (x)
#define DBUS_TOE 0
void vTaskDelay(unsigned x);
void vTaskDelayUntil(TickType_t *last, unsigned period);
TickType_t xTaskGetTickCount(void);
bool toe_is_error(unsigned x);
const RC_ctrl_t *get_remote_control_point(void);
uint8_t remote_control_is_online(void);
const float *get_gyro_data_point(void);
const float *get_INS_angle_point(void);
const motor_measure_t *get_chassis_motor_measure_point(unsigned x);
'''
    prototypes = '''
void set_Limit_speed_cybergear(MI_Motor *m,float v);
void set_position_cybergear(MI_Motor *m,float v);
'''
    (tmp/'leg_syntax.c').write_text(preamble+mi+'\n'+types+'\n'+macros+'\n'+prototypes+source,encoding='utf-8')
    subprocess.run([gcc,'-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DDM_WHEEL_JOINT_TEST=0','-std=c99','-Werror=implicit-function-declaration','-fsyntax-only',
                    '-I'+str(tmp),'-I'+str(root/'application'),str(tmp/'leg_syntax.c')],check=True)
    print('PASS: actual leg task syntax with host HAL/RTOS declarations')

    # Execute the actual forward/inverse functions, not a Python reimplementation.
    geometry_main = '''
#include <assert.h>
#include <stdio.h>
const dm_joint_config_t dm_joint_config[4] = DM_JOINT_CONFIG_INITIALIZER;
/* These hardware/RTOS paths must not execute during a geometry test. */
void set_Limit_speed_cybergear(MI_Motor *m,float v) {assert(0);}
void set_position_cybergear(MI_Motor *m,float v) {assert(0);}
void vTaskDelay(unsigned x) {assert(0);}
void vTaskDelayUntil(TickType_t *x,unsigned y) {assert(0);}
TickType_t xTaskGetTickCount(void) {assert(0);return 0;}
uint32_t HAL_GetTick(void) {assert(0);return 0;}
bool toe_is_error(unsigned x) {assert(0);return true;}
const RC_ctrl_t *get_remote_control_point(void) {assert(0);return NULL;}
uint8_t remote_control_is_online(void) {assert(0);return 0;}
const float *get_gyro_data_point(void) {assert(0);return NULL;}
const float *get_INS_angle_point(void) {assert(0);return NULL;}
const motor_measure_t *get_chassis_motor_measure_point(unsigned x) {assert(0);return NULL;}
bool dm_feedback_read(unsigned i,dm_feedback_t *out) {assert(0);return false;}
float dm_joint_position(unsigned i,float p) {assert(0);return 0;}
bool dm_special(unsigned i,uint8_t cmd) {assert(0);return false;}
bool dm_position(unsigned i,float q) {assert(0);return false;}
bool dm_feedback_ready(bool enabled) {assert(0);return false;}
int main(void) {
    double angle,length,height;
    const float measured[4]={-1.394102f,1.358244f,1.354429f,-1.36511f};
    for(unsigned i=0;i<4;i++) {
        float q=dm_joint_config[i].direction*(measured[i]-dm_joint_config[i].zero);
        assert(fabsf(q-DM_REFERENCE_JOINT_RAD)<2e-6f);
        assert(fabsf(dm_joint_config[i].zero+dm_joint_config[i].direction*q-measured[i])<2e-6f);
    }
    compute_leg(DM_REFERENCE_JOINT_RAD,DM_REFERENCE_JOINT_RAD,&angle,&length,&height);
    double expected_height=150.0/sqrt(2.0)+sqrt(288.0*288.0-pow(100.0+150.0/sqrt(2.0),2));
    assert(fabs(angle-M_PI/2)<1e-5 && fabs(height-expected_height)<1e-3);
    for(int k=0;k<3;k++) {
        double requested_angle=1.40+0.15*k;
        leg_move.Target_left_angle=leg_move.Target_right_angle=requested_angle;
        leg_move.Target_left_heigth=leg_move.Target_right_heigth=280.0f;
        leg_geometry_valid=true;
        CalculateLegParameters(false);CalculateLegParameters(true);
        assert(leg_geometry_valid);
        compute_leg(leg_move.DM_MotorTarget_angle[0],leg_move.DM_MotorTarget_angle[1],&angle,&length,&height);
        assert(fabs(angle-requested_angle)<2e-5 && fabs(height-280)<0.01);
        compute_leg(leg_move.DM_MotorTarget_angle[3],leg_move.DM_MotorTarget_angle[2],&angle,&length,&height);
        assert(fabs(angle-requested_angle)<2e-5 && fabs(height-280)<0.01);
    }
    printf("PASS: measured offsets, 45-deg pose height %.3f mm, both-leg FK/IK round trips\\n",expected_height);
}
'''
    geometry = tmp/'geometry.c'
    geometry.write_text(preamble+mi+'\n'+types+'\n'+macros+'\n'+prototypes+source+geometry_main,encoding='utf-8')
    exe = tmp/'geometry.exe'
    subprocess.run([gcc,'-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DDM_WHEEL_JOINT_TEST=0','-std=c99','-ffunction-sections','-fdata-sections',
                    '-I'+str(tmp),'-I'+str(root/'application'),str(geometry),
                    '-Wl,--gc-sections','-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)

    hold_support = geometry_main.split('int main(void)')[0]
    hold_support = hold_support.replace('const dm_joint_config_t dm_joint_config[4]', '''static RC_ctrl_t mock_rc;
static float mock_angles[3], mock_motor[4];
static uint32_t mock_now;
static bool mock_online=true,mock_ready=true,mock_enabled=false;
static unsigned enable_calls,disable_calls,position_calls;
const dm_joint_config_t dm_joint_config[4]''')
    replacements = {
        'uint32_t HAL_GetTick(void) {assert(0);return 0;}': 'uint32_t HAL_GetTick(void) {return mock_now;}',
        'uint8_t remote_control_is_online(void) {assert(0);return 0;}': 'uint8_t remote_control_is_online(void) {return mock_online;}',
        'bool dm_feedback_read(unsigned i,dm_feedback_t *out) {assert(0);return false;}': 'bool dm_feedback_read(unsigned i,dm_feedback_t *out) {out->position=mock_motor[i];out->state=mock_enabled;out->timestamp=mock_now;out->received=mock_ready;return mock_ready;}',
        'float dm_joint_position(unsigned i,float p) {assert(0);return 0;}': 'float dm_joint_position(unsigned i,float p) {return dm_joint_config[i].direction*(p-dm_joint_config[i].zero);}',
        'bool dm_special(unsigned i,uint8_t cmd) {assert(0);return false;}': 'bool dm_special(unsigned i,uint8_t cmd) {(void)i;if(cmd==0xFC){enable_calls++;mock_enabled=true;}else if(cmd==0xFD){disable_calls++;mock_enabled=false;}else assert(0);return true;}',
        'bool dm_position(unsigned i,float q) {assert(0);return false;}': 'bool dm_position(unsigned i,float q) {assert(fabsf(q-DM_REFERENCE_JOINT_RAD)<2e-6f);position_calls++;return true;}',
        'bool dm_feedback_ready(bool enabled) {assert(0);return false;}': 'bool dm_feedback_ready(bool enabled) {return mock_ready&&(!enabled||mock_enabled);}',
    }
    for old,new in replacements.items():
        assert old in hold_support
        hold_support=hold_support.replace(old,new)
    hold_main = '''int main(void) {
    leg_move.chassis_RC=&mock_rc;
    leg_move.chassis_INS_angle=mock_angles;
    for(unsigned i=0;i<4;i++) mock_motor[i]=dm_joint_config[i].zero+dm_joint_config[i].direction*DM_REFERENCE_JOINT_RAD;
    mock_rc.rc.s[1]=3;hold_test_tick();assert(enable_calls==0 && dm_hold_state==0);
    mock_rc.rc.s[1]=1;hold_test_tick();assert(dm_hold_state==1);
    mock_rc.rc.s[1]=3;hold_test_tick();assert(dm_hold_state==2 && enable_calls==4 && position_calls>=8);
    assert(!leg_control_ready() && !leg_running);
    mock_now=DM_HOLD_DURATION_MS;hold_test_tick();assert(dm_hold_state==3 && dm_hold_reason==4 && disable_calls>=4);
    assert(dm_hold_last_exit_reason==4 && dm_hold_exit_disabled_mask==0 && dm_hold_exit_feedback[0].state==1);
    unsigned previous=enable_calls;hold_test_tick();assert(enable_calls==previous);
    mock_rc.rc.s[1]=1;hold_test_tick();assert(dm_hold_last_exit_reason==4);mock_rc.rc.s[1]=3;hold_test_tick();assert(dm_hold_state==2);
    mock_online=false;hold_test_tick();assert(dm_hold_state==3 && dm_hold_reason==1);
    previous=enable_calls;mock_online=true;hold_test_tick();assert(enable_calls==previous);
    mock_rc.rc.s[1]=1;hold_test_tick();mock_rc.rc.s[1]=3;hold_test_tick();
    mock_motor[0]+=0.1f;hold_test_tick();assert(dm_hold_state==3 && dm_hold_reason==2);
    mock_motor[0]-=0.1f;
    mock_rc.rc.s[1]=1;hold_test_tick();mock_rc.rc.s[1]=3;hold_test_tick();
    mock_ready=false;hold_test_tick();assert(dm_hold_state==3 && dm_hold_reason==3);
    puts("PASS: actual hold state machine: arming, immutable targets, 8s limit, remote loss, drift, missing feedback, wheel lockout");
}
'''
    (tmp/'hold_test.c').write_text(preamble+mi+'\n'+types+'\n'+macros+'\n'+prototypes+source+hold_support+hold_main,encoding='utf-8')
    exe=tmp/'hold_test.exe'
    subprocess.run([gcc,'-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DDM_WHEEL_JOINT_TEST=0','-std=c99','-DDM_HEIGHT_TEST=0','-DDM_HOLD_TEST=1','-DDM_FEEDBACK_ONLY=0','-I'+str(tmp),'-I'+str(root/'application'),str(tmp/'hold_test.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)

    joint_main='''
volatile uint8_t wheel_test_state;
static void joint_reset(void){
 mock_now=0;mock_online=mock_ready=true;mock_enabled=false;
 hold_active=hold_armed=hold_fault=height_test_consumed=false;wheel_test_state=0;
 leg_move.chassis_RC=&mock_rc;leg_move.chassis_INS_angle=mock_angles;
 for(unsigned i=0;i<4;i++)mock_motor[i]=dm_joint_config[i].zero+dm_joint_config[i].direction*DM_REFERENCE_JOINT_RAD;
 mock_rc.rc.s[1]=1;hold_test_tick();mock_rc.rc.s[1]=3;hold_test_tick();
 assert(dm_hold_state==2 && !leg_wheel_bench_ready());
}
int main(void){
 assert(DM_WHEEL_JOINT_TEST && DM_HOLD_TEST && !DM_FEEDBACK_ONLY && !DM_HEIGHT_TEST);
 joint_reset();mock_now=499;hold_test_tick();assert(!leg_wheel_bench_ready());
 mock_now=500;hold_test_tick();assert(leg_wheel_bench_ready());
 wheel_test_state=2;mock_now=1000;hold_test_tick();assert(leg_wheel_bench_ready());
 for(unsigned i=0;i<4;i++)assert(fabsf(hold_target[i]-DM_REFERENCE_JOINT_RAD)<2e-6f);
 wheel_test_state=3;hold_test_tick();assert(dm_hold_state==3 && dm_hold_last_exit_reason==7 && !mock_enabled && !leg_wheel_bench_ready());
 unsigned previous=enable_calls;mock_rc.rc.s[1]=1;hold_test_tick();mock_rc.rc.s[1]=3;hold_test_tick();
 assert(enable_calls==previous && dm_hold_reason==6 && dm_hold_last_exit_reason==7);
 joint_reset();mock_now=500;mock_motor[0]+=0.06f;assert(!leg_wheel_bench_ready());hold_test_tick();assert(dm_hold_last_exit_reason==2 && !mock_enabled);
 joint_reset();mock_now=500;mock_ready=false;assert(!leg_wheel_bench_ready());hold_test_tick();assert(dm_hold_last_exit_reason==3);
 joint_reset();mock_now=500;mock_online=false;assert(!leg_wheel_bench_ready());hold_test_tick();assert(dm_hold_last_exit_reason==1);
 puts("PASS: actual joint hold gate, fixed measured targets, 500ms settle, no height change, wheel completion disables legs, one-shot, drift/feedback/RC interlock");
}
'''
    (tmp/'joint_hold.c').write_text(preamble+mi+'\n'+types+'\n'+macros+'\n'+prototypes+source+hold_support+joint_main,encoding='utf-8')
    exe=tmp/'joint_hold.exe'
    subprocess.run([gcc,'-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DDM_WHEEL_JOINT_TEST=1','-DDM_WHEEL_RETRACT_TEST=0','-std=c99','-I'+str(tmp),'-I'+str(root/'application'),str(tmp/'joint_hold.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)

    height_support=hold_support.replace(
        'assert(fabsf(q-DM_REFERENCE_JOINT_RAD)<2e-6f);position_calls++;return true;',
        'assert(fabsf(q-DM_REFERENCE_JOINT_RAD)<DM_HEIGHT_TEST_MAX_JOINT_DELTA_RAD);mock_motor[i]=dm_joint_config[i].zero+dm_joint_config[i].direction*q;position_calls++;return true;')
    height_main='''int main(void) {
    assert(DM_HEIGHT_TEST==1);
    leg_move.chassis_RC=&mock_rc;leg_move.chassis_INS_angle=mock_angles;
    for(unsigned i=0;i<4;i++) mock_motor[i]=dm_joint_config[i].zero+dm_joint_config[i].direction*DM_REFERENCE_JOINT_RAD;
    mock_rc.rc.s[1]=1;hold_test_tick();mock_rc.rc.s[1]=3;hold_test_tick();
    assert(dm_hold_state==2 && enable_calls==4 && !leg_control_ready());
    float base=height_base_left, previous=0;
    float rejected[4];assert(!height_test_targets(0.001f,rejected));assert(!height_test_targets(-20.001f,rejected));
    for(mock_now=20;mock_now<DM_HEIGHT_TEST_DURATION_MS;mock_now+=20) {
        hold_test_tick();assert(dm_hold_state==2);
        assert(dm_height_offset_mm<=0 && dm_height_offset_mm>=-20.00001f);
        assert(dm_height_offset_mm<=previous);previous=dm_height_offset_mm;
        if(mock_now==21000) {
            compute_leg_position();
            assert(fabsf(leg_move.Reality_left_heigth-base+20.0f)<0.03f);
            assert(fabsf(leg_move.Reality_right_heigth-height_base_right+20.0f)<0.03f);
        }
    }
    assert(dm_height_offset_mm==-20.0f && dm_height_peak_offset_mm==0.0f && dm_height_min_offset_mm==-20.0f);
    assert(fabsf(dm_height_min_left_mm+20.0f)<0.03f && fabsf(dm_height_min_right_mm+20.0f)<0.03f);
    for(unsigned i=0;i<4;i++) assert(fabsf(hold_target[i]-DM_REFERENCE_JOINT_RAD)>0.001f);
    hold_test_tick();assert(dm_hold_state==3 && dm_hold_last_exit_reason==4 && dm_hold_exit_elapsed==23000);
    unsigned before=enable_calls;
    float saved_target=dm_hold_exit_target[0];
    uint32_t saved_exit_tick=dm_hold_exit_tick;
    mock_now+=20000;
    mock_rc.rc.s[1]=1;hold_test_tick();/* Same valid pose must still be rejected after one attempt. */mock_rc.rc.s[1]=3;hold_test_tick();
    assert(dm_hold_state==3 && dm_hold_reason==6 && dm_hold_last_exit_reason==4 && enable_calls==before);
    assert(dm_hold_exit_elapsed==23000 && dm_hold_exit_tick==saved_exit_tick && dm_hold_exit_target[0]==saved_target);
    puts("PASS: actual height trajectory -20mm/no return, fixed angles, limits, 23s exit, second attempt rejected before enable");
}
'''
    (tmp/'height_test.c').write_text(preamble+mi+'\n'+types+'\n'+macros+'\n'+prototypes+source+height_support+height_main,encoding='utf-8')
    exe=tmp/'height_test.exe'
    subprocess.run([gcc,'-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DDM_WHEEL_JOINT_TEST=0','-std=c99','-DDM_HEIGHT_TEST=1','-DDM_HOLD_TEST=1','-DDM_FEEDBACK_ONLY=0','-I'+str(tmp),'-I'+str(root/'application'),str(tmp/'height_test.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)

    retract_joint_main='''
volatile uint8_t wheel_test_state;
int main(void){
 assert(DM_WHEEL_JOINT_TEST && DM_WHEEL_RETRACT_TEST && DM_HEIGHT_TEST && DM_HEIGHT_RAMP_MS==4000U);
 leg_move.chassis_RC=&mock_rc;leg_move.chassis_INS_angle=mock_angles;
 for(unsigned i=0;i<4;i++)mock_motor[i]=dm_joint_config[i].zero+dm_joint_config[i].direction*DM_REFERENCE_JOINT_RAD;
 mock_rc.rc.s[1]=1;hold_test_tick();mock_rc.rc.s[1]=3;hold_test_tick();
 assert(dm_hold_state==2 && !leg_wheel_bench_ready());float previous=0;
 for(mock_now=20;mock_now<=5500;mock_now+=20){
  hold_test_tick();assert(dm_hold_state==2);
  assert(dm_height_offset_mm<=0 && dm_height_offset_mm>=-5.00001f && dm_height_offset_mm<=previous);previous=dm_height_offset_mm;
  if(mock_now<5500)assert(!leg_wheel_bench_ready());
 }
 assert(leg_wheel_bench_ready() && dm_height_offset_mm==-5.0f);
 assert(fabsf(leg_move.Reality_left_heigth-height_base_left+5)<0.03f && fabsf(leg_move.Reality_right_heigth-height_base_right+5)<0.03f);
 wheel_test_state=2;
 for(;mock_now<7500;mock_now+=20){hold_test_tick();assert(leg_wheel_bench_ready() && dm_height_offset_mm==-5.0f);}
 wheel_test_state=3;hold_test_tick();assert(dm_hold_last_exit_reason==7 && !mock_enabled && dm_height_peak_offset_mm==0);
 unsigned before=enable_calls;mock_rc.rc.s[1]=1;hold_test_tick();mock_rc.rc.s[1]=3;hold_test_tick();assert(enable_calls==before && dm_hold_reason==6);
 puts("PASS: actual joint retract only 5mm over 4s, wheel gate blocked through ramp and settle, fixed retracted pose during wheels, no powered return, one-shot and disable on completion");
}
'''
    (tmp/'joint_retract.c').write_text(preamble+mi+'\n'+types+'\n'+macros+'\n'+prototypes+source+height_support+retract_joint_main,encoding='utf-8')
    exe=tmp/'joint_retract.exe'
    subprocess.run([gcc,'-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DDM_WHEEL_JOINT_TEST=1','-DDM_WHEEL_RETRACT_TEST=1','-std=c99','-I'+str(tmp),'-I'+str(root/'application'),str(tmp/'joint_retract.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)

    chassis_h = re.sub(r'^#include .*$', '', load(root/'application/chassis_task.h'), flags=re.M)
    chassis = re.sub(r'^#include .*$', '', load(root/'application/chassis_task.c'), flags=re.M)
    extra = '''
const float *get_CAR_angle(void);
const float *get_Leg_length(void);
const MI_Motor *get_MI_Motor_address(void);
void remote_control_init(void);
bool leg_control_ready(void);
void wheel_feedback_monitor_tick(void);
bool wheel_control_feedback_ready(void);
bool send_9025motor_off_command(uint8_t id);
bool send_9025motor_enable_command(uint8_t id);
bool send_9025torque_control_command(uint8_t id,int16_t value);
'''
    (tmp/'chassis_syntax.c').write_text(preamble+mi+'\n'+chassis_h+'\n'+extra+chassis,encoding='utf-8')
    subprocess.run([gcc,'-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DDM_WHEEL_JOINT_TEST=0','-std=c99','-Werror=implicit-function-declaration','-fsyntax-only',
                    '-I'+str(tmp),'-I'+str(root/'application'),str(tmp/'chassis_syntax.c')],check=True)
    print('PASS: actual chassis task syntax with host HAL/RTOS declarations')

for project_path in [root/'MDK-ARM/standard_tpye_c.uvprojx', root/'MDK-ARM/standard_tpye_c_dm.uvprojx']:
    if not project_path.exists():
        continue
    project = ET.parse(project_path)
    for target in project.findall('.//Targets/Target'):
        paths = [n.text.replace('/', '\\').lower() for n in target.findall('.//Files/File/FilePath')]
        assert len(paths) == len(set(paths)), 'Duplicate source in target'
        for name in ['dm_motor.c', 'cybergear.c', 'can_receive.c']:
            assert sum(p.endswith('\\'+name) for p in paths) == 1
        assert not any(p.endswith('\\mi_motor_drive.c') for p in paths)
leg = load(root/'application/Leg_control_task.c')
assert 'DM_MOTOR[4].' not in leg and 'pos_speed_ctrl(' not in leg
assert 'vTaskDelayUntil' in leg and 'dm_special(i, 0xFD)' in leg
assert '#define DM_CALIBRATION_CONFIRMED 0' in load(root/'application/dm_config.h')
assert '#define DM_FEEDBACK_ONLY (!DM_WHEEL_JOINT_TEST)' in load(root/'application/dm_config.h')
assert '#define DM_HOLD_TEST DM_WHEEL_JOINT_TEST' in load(root/'application/dm_config.h')
assert '#define DM_HEIGHT_TEST (DM_WHEEL_JOINT_TEST && DM_WHEEL_RETRACT_TEST)' in load(root/'application/dm_config.h')
print('PASS: project registration, removed invalid paths, calibration default')
