"""Test the actual RAM-only reversible PID probe; no hardware."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1]
s=(root/'application/CAN_receive.c').read_text(encoding='gbk')
a=s.index('volatile uint8_t wheel_pid_probe_state');b=s.index('volatile uint8_t wheel_accel_probe_state',a)
source=s[a:b]
code=r'''#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <assert.h>
#include <string.h>
#include "dm_config.h"
typedef struct {struct {uint8_t s[2];}rc;}RC_ctrl_t;
typedef struct {int16_t speed_rpm;}M;
static RC_ctrl_t rc;static M motor_chassis[2];
static uint32_t now,wheel_feedback_count[2],wheel_feedback_tick[2],wheel_compat_pid_count[2];
static uint8_t wheel_compat_pid_raw[2][8],wheel_trace_frozen;
static uint8_t actual[8]={0x30,0,100,100,50,40,50,50};
static bool online=true;static unsigned writes,closes,mode,read_calls;
uint32_t HAL_GetTick(void){return now;}
void osDelay(unsigned ms){now+=ms;}
uint32_t __get_PRIMASK(void){return 0;}void __disable_irq(void){}void __set_PRIMASK(uint32_t v){(void)v;}
const RC_ctrl_t*get_remote_control_point(void){return &rc;}
uint8_t remote_control_is_online(void){return online;}
static void wheel_status_tick(void){}
static bool wheel_test_send(uint16_t id,uint8_t*b){
 assert(id==0x141 || id==0x143);
 if(b[0]==0x80){closes++;return true;}
 assert(id==0x140U+WHEEL_TEST_MOTOR_ID && (b[0]==0x30 || b[0]==0x31));
 if(b[0]==0x30){
  read_calls++;
  if(mode==3 && read_calls==2)return true;
  memcpy(wheel_compat_pid_raw[WHEEL_TEST_INDEX],actual,8);wheel_compat_pid_count[WHEEL_TEST_INDEX]++;return true;
 }
 writes++;
 assert(b[1]==0 && b[2]==100 && b[3]==100 && b[6]==50 && b[7]==50);
 assert((b[5]==WHEEL_PID_TRIAL_KI && b[4]==WHEEL_PID_TRIAL_KP) || (b[5]==40 && b[4]==50));
 if(mode==4 && b[5]==40)return false;
 if(!(mode==5 && b[5]==WHEEL_PID_TRIAL_KI)){memcpy(actual,b,8);actual[0]=0x30;}
 if(mode==2 && b[5]==WHEEL_PID_TRIAL_KI)return false;
 if(mode==6 && b[5]==WHEEL_PID_TRIAL_KI)online=false;
 return true;
}
'''+source+r'''
static void reset(unsigned m){
 now=1000;online=true;mode=m;writes=closes=read_calls=0;
 actual[4]=50;actual[5]=40;wheel_pid_probe_state=wheel_pid_probe_reason=wheel_pid_restore_required=0;
 wheel_pid_probe_consumed=false;wheel_trace_frozen=0;
 for(unsigned i=0;i<2;i++){wheel_feedback_count[i]=1;wheel_feedback_tick[i]=now;motor_chassis[i].speed_rpm=0;}
 rc.rc.s[1]=3;wheel_pid_probe_tick();assert(writes==0);
 rc.rc.s[1]=1;wheel_pid_probe_tick();assert(wheel_pid_probe_state==1);
}
static void run(void){rc.rc.s[1]=3;wheel_pid_probe_tick();assert(wheel_pid_probe_state==5 && wheel_trace_frozen);}
int main(void){
 reset(0);run();assert(writes==2 && closes==4 && actual[5]==40 && wheel_pid_probe_reason==0 && !wheel_pid_restore_required);
 assert(wheel_pid_before[5]==40 && wheel_pid_trial[5]==WHEEL_PID_TRIAL_KI && wheel_pid_restored[5]==40);
 wheel_pid_probe_tick();assert(writes==2);
 reset(0);actual[4]=51;run();assert(writes==0 && wheel_pid_probe_reason==8);
 reset(2);run();assert(actual[5]==40 && wheel_pid_probe_reason==4 && !wheel_pid_restore_required);
 reset(3);run();assert(actual[5]==40 && wheel_pid_probe_reason==7 && !wheel_pid_restore_required);
 reset(4);run();assert(actual[5]==WHEEL_PID_TRIAL_KI && wheel_pid_restore_required && wheel_pid_probe_reason==10 && writes==4);
 reset(5);run();assert(actual[5]==40 && wheel_pid_probe_reason==9 && !wheel_pid_restore_required);
 reset(6);run();assert(actual[5]==40 && wheel_pid_probe_reason==1 && !wheel_pid_restore_required);
 reset(0);rc.rc.s[1]=3;assert(wheel_pid_apply_for_drive());
 assert(actual[5]==WHEEL_PID_TRIAL_KI && actual[4]==WHEEL_PID_TRIAL_KP && wheel_pid_restore_required);
 assert(wheel_pid_restore_after_drive() && actual[5]==40 && actual[4]==50 && !wheel_pid_restore_required);
 reset(2);rc.rc.s[1]=3;assert(!wheel_pid_apply_for_drive());
 assert(wheel_pid_restore_after_drive() && actual[5]==40);
 reset(3);rc.rc.s[1]=3;assert(!wheel_pid_apply_for_drive());
 assert(wheel_pid_restore_after_drive() && actual[5]==40);
 reset(0);actual[4]=51;rc.rc.s[1]=3;assert(!wheel_pid_apply_for_drive() && writes==0);
 reset(4);rc.rc.s[1]=3;assert(wheel_pid_apply_for_drive());
 assert(!wheel_pid_restore_after_drive() && wheel_pid_restore_required && wheel_pid_probe_reason==10);
 puts("PASS: actual PID probe read/write/read/restore/read, closed-only opcode whitelist, baseline mismatch abort, one-shot, uncertain write/read failure rollback, restore failure flag, rollback after RC loss");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 for motor_id in [1,3]:
  subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-std=c99','-Wall','-Wextra','-Werror','-DWHEEL_TEST_MOTOR_ID='+str(motor_id),'-I'+str(root/'application'),str(p/'test.c'),'-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
