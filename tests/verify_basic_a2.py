"""Test the actual unified A2 controller and actual CAN speed packing."""
from pathlib import Path
import tempfile,subprocess
root=Path(__file__).resolve().parents[1]
src=(root/'application/CAN_receive.c').read_text(encoding='gbk')
a=src.index('bool send_9025speed_control_command(');b=src.index('{',a)+1;depth=1
while depth:depth+=(src[b]=='{')-(src[b]=='}');b+=1
sender=src[a:b]
code=r'''
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dm_config.h"
typedef struct{struct{int16_t ch[5];uint8_t s[2];}rc;}RC_ctrl_t;
typedef struct{int16_t speed_rpm;}M;
typedef struct{const RC_ctrl_t*chassis_RC;const float*carangle,*chassis_gyro_data,*chassis_INS_angle;const M*motomeasure1,*motomeasure2;}chassis_move_t;
volatile uint8_t INS_calibration_state=2,basic_pro_leg_stop_request;
volatile uint32_t INS_sample_count=1,INS_sample_tick,leg_bench_not_ready_mask;
volatile uint8_t wheel_diag_raw[2][7][8];
static RC_ctrl_t rc;static M motors[2];static float angle,gyro[3],angles[3];static uint32_t now;
static bool online=true,leg=true,feedback=true,prepare_ok=true,restore_ok=true,tx_ok=true,enable_ok=true;
static unsigned prepares,restores,offs[2],ons[2],writes[2],polls;static int32_t last[2];
uint32_t HAL_GetTick(void){return now;}
uint8_t remote_control_is_online(void){return online;}
bool leg_wheel_bench_ready(void){return leg;}
bool wheel_control_feedback_ready(void){return feedback;}
void wheel_feedback_monitor_tick(void){polls++;}
void wheel_basic_trace_begin(void){}void wheel_basic_trace_freeze(void){}void wheel_basic_status_poll(void){}
bool wheel_basic_speed_prepare(void){prepares++;return prepare_ok;}
bool wheel_basic_speed_restore(void){restores++;return restore_ok;}
bool send_9025motor_off_command(uint8_t id){offs[id==3]++;return true;}
bool send_9025motor_enable_command(uint8_t id){assert(writes[0] && writes[1] && last[0]==0 && last[1]==0);ons[id==3]++;return enable_ok;}
static bool wheel_test_send(uint16_t id,uint8_t*b){
 assert(id==0x141 || id==0x143);assert(b[0]==0xA2 && b[1]==0 && b[2]==0 && b[3]==4);
 unsigned i=id==0x143;int32_t v;memcpy(&v,b+4,4);assert(v>=-24000 && v<=24000);last[i]=v;writes[i]++;return tx_ok;
}
SENDER
#include "basic_a2_controller.h"
static chassis_move_t m;
static void setup(void){
 now=1000;memset(&rc,0,sizeof rc);rc.rc.s[1]=1;
 angle=BASIC_PRO_NEUTRAL_DEG/57.295779513f;memset(gyro,0,sizeof gyro);memset(angles,0,sizeof angles);memset(motors,0,sizeof motors);
 online=leg=feedback=prepare_ok=restore_ok=tx_ok=enable_ok=true;prepares=restores=polls=0;
 memset(offs,0,sizeof offs);memset(ons,0,sizeof ons);memset(writes,0,sizeof writes);memset(last,0,sizeof last);
 basic_pro_state=0;basic_pro_stop_reason=0;basic_pro_run_count=0;basic_a2_restore_fault=0;basic_a2_trim=0;
 basic_pro_neutral_deg=BASIC_PRO_NEUTRAL_DEG;INS_calibration_state=2;INS_sample_count=1;INS_sample_tick=now;
 m=(chassis_move_t){&rc,&angle,gyro,angles,&motors[0],&motors[1]};basic_pro_tick(&m);rc.rc.s[1]=3;
}
static void tick(void){now+=10;INS_sample_tick=now;basic_pro_tick(&m);}
int main(void){
 setup();tick();assert(basic_pro_state==2 && prepares==1 && ons[0]==1 && ons[1]==1);
 angle=(BASIC_PRO_NEUTRAL_DEG-2)/57.295779513f;tick();assert(last[0]>0 && last[1]<0 && fabsf(basic_pro_diag[11]-50)<.01f);
 angle=(BASIC_PRO_NEUTRAL_DEG+2)/57.295779513f;tick();assert(last[0]<0 && last[1]>0);
 angle=BASIC_PRO_NEUTRAL_DEG/57.295779513f;gyro[1]=-.1f;tick();assert(last[0]>0 && last[1]<0);gyro[1]=0;
 rc.rc.ch[1]=660;for(unsigned i=0;i<100;i++)tick();assert(fabsf(basic_pro_diag[5]-120)<.01f && last[0]>0 && last[1]<0);
 rc.rc.ch[1]=0;for(unsigned i=0;i<100;i++)tick();assert(fabsf(basic_pro_diag[5])<.01f && abs(last[0])<=1);
 rc.rc.ch[1]=-660;for(unsigned i=0;i<100;i++)tick();assert(last[0]<0 && last[1]>0);
 angle=(BASIC_PRO_NEUTRAL_DEG-10)/57.295779513f;gyro[1]=-2;tick();assert(fabsf(basic_pro_diag[11]-180)<.01f && fabsf(basic_pro_diag[6])<=60 && abs(last[0])<=24000 && abs(last[1])<=24000);
 rc.rc.s[1]=1;tick();assert(basic_pro_state==0 && restores==1 && offs[0] && offs[1]);
 setup();tick();for(unsigned i=0;i<801 && basic_pro_state==2;i++)tick();assert(basic_pro_stop_reason==12 && restores==1);
 for(unsigned f=0;f<7;f++){
  setup();tick();if(f==0)online=false;if(f==1)leg=false;if(f==2)feedback=false;if(f==3)INS_calibration_state=1;if(f==4)angle=NAN;if(f==5)angle=.5f;if(f==6)tx_ok=false;
  tick();assert(basic_pro_state==3 && restores && offs[0] && offs[1]);
 }
 setup();angle=.1f;tick();assert(basic_pro_state==1 && prepares==0);
 setup();prepare_ok=false;tick();assert(basic_pro_stop_reason==8 && !ons[0] && restores==1);
 setup();enable_ok=false;tick();assert(basic_pro_stop_reason==8 && restores==1 && offs[0] && offs[1]);
 setup();tick();motors[0].speed_rpm=301;for(unsigned i=0;i<12;i++)tick();assert(basic_pro_stop_reason==9);
 setup();tick();restore_ok=false;rc.rc.s[1]=1;tick();assert(basic_a2_restore_fault && basic_pro_state==3 && !basic_a2_armed);
 rc.rc.s[1]=3;tick();assert(prepares==1);rc.rc.s[1]=1;restore_ok=true;now+=600;tick();assert(!basic_a2_restore_fault && basic_a2_armed);
 assert(!send_9025speed_control_command(2,0,1024));assert(!send_9025speed_control_command(1,0,2049));
 tx_ok=true;assert(send_9025speed_control_command(1,999999,1024) && last[0]==24000);
 puts("PASS actual A2-only controller: degree/rate signs, drive/release/reverse, balance priority, speed packing, PID restore/rearm lockout, 8s exit and RC/IMU/leg/feedback/TX/tilt/speed guards");
}
'''
code=code.replace('SENDER',sender).replace('#include <stdio.h>','#include <stdio.h>\n#include <stdlib.h>')
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-std=c99','-Wall','-Wextra','-Werror','-I'+str(root/'application'),str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
