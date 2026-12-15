"""Check actual disabled balance plumbing: units, dt, protocol bounds and IMU frame."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1]
s=(root/'application/chassis_task.c').read_text(encoding='gbk');can=(root/'application/CAN_receive.c').read_text(encoding='gbk');ins=(root/'application/INS_task.c').read_text(encoding='gbk')
def fn(src,name):
 a=src.index(name);b=src.index('{',a);n=1;i=b+1
 while n:n+=(src[i]=='{')-(src[i]=='}');i+=1
 return src[a:i]
code=r'''#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#define CHASSIS_TORQUE_PROTOCOL_LIMIT 2048.0f
#define CHASSIS_ANGLE_RATE_MAX_GAP_MS 100U
#define DM_FEEDBACK_TIMEOUT_MS 100U
#define Mechanical_angle 1.0f
typedef float fp32;
typedef struct {const float *carangle;float lastcarangle,caranglespeed;uint32_t angle_sample_tick;uint8_t angle_rate_valid;int givecurrent1,givecurrent2;} chassis_move_t;
static uint32_t now,wheel_feedback_count[2],wheel_feedback_tick[2];
static float balance_P=-150.0f,balance_D=0.0f,INS_gyro[3]={1,2,3};
uint32_t HAL_GetTick(void){return now;}
static int16_t packed_current;static uint16_t packed_id;
static bool wheel_test_send(uint16_t id,uint8_t *b){assert(b[0]==0xA1 && b[1]==0 && b[2]==0 && b[3]==0 && b[6]==0 && b[7]==0);packed_id=id;packed_current=(int16_t)((uint16_t)b[4]|((uint16_t)b[5]<<8));return true;}
'''+fn(s,'float limit_value(')+fn(s,'void calculate_car_angular_velocity(')+fn(s,'void balance(')+fn(can,'bool wheel_control_feedback_ready(')+fn(can,'bool send_9025torque_control_command(')+fn(ins,'extern const fp32 *get_gyro_data_point(')+r'''
int main(void){
 assert(limit_value(2408)==2048 && limit_value(-2408)==-2048 && limit_value(NAN)==0 && limit_value(INFINITY)==0);
 float angle=0;chassis_move_t m={.carangle=&angle};now=100;calculate_car_angular_velocity(&m);assert(m.caranglespeed==0);
 now=110;angle=.01f;calculate_car_angular_velocity(&m);assert(fabsf(m.caranglespeed+.8f)<1e-5);
 now=130;angle=.03f;calculate_car_angular_velocity(&m);assert(fabsf(m.caranglespeed+.96f)<1e-5);
 float previous=m.caranglespeed;calculate_car_angular_velocity(&m);assert(m.caranglespeed==previous);
 now=500;angle=1;calculate_car_angular_velocity(&m);assert(m.caranglespeed==0);
 now=0xfffffff8U;m.angle_sample_tick=now;m.lastcarangle=angle;now+=20;angle+=.02f;calculate_car_angular_velocity(&m);assert(fabsf(m.caranglespeed+.8f)<1e-4);
 angle=NAN;balance(&m);assert(m.givecurrent1==0 && m.givecurrent2==0);
 angle=1;now+=10;balance(&m);assert(m.givecurrent1==-2048 && m.givecurrent2==-2048);
 send_9025torque_control_command(1,32767);assert(packed_id==0x141 && packed_current==2048);
 send_9025torque_control_command(3,-32768);assert(packed_id==0x143 && packed_current==-2048);
 send_9025torque_control_command(1,-64);assert(packed_current==-64);
 assert(!wheel_control_feedback_ready());wheel_feedback_count[0]=wheel_feedback_count[1]=1;
 now=1000;wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;assert(wheel_control_feedback_ready());
 now+=101;assert(!wheel_control_feedback_ready());
 assert(get_gyro_data_point()==INS_gyro);
 puts("PASS: actual 2048 symmetric clamp and signed A1 bytes, nonfinite zero, real 10/20ms derivatives, duplicate/stale tick reset, rollover, wheel feedback timeout and AHRS-frame gyro accessor");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-std=c99','-Wall','-Wextra','-Werror',str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
