"""Exercise the actual wheel drive state machine without hardware."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1]
s=(root/'application/CAN_receive.c').read_text(encoding='gbk')
def fn(name):
 a=s.index(name);b=s.index('{',a);depth=1;i=b+1
 while depth:
  depth+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[a:i]
start=s.index('volatile uint8_t wheel_test_state, wheel_test_reason;')
end=s.index('static void wheel_test_stop',start)
code=r'''#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dm_config.h"
typedef struct {struct {uint8_t s[2];}rc;}RC_ctrl_t;
typedef struct {int16_t speed_rpm;uint16_t ecd;}M;
static M motor_chassis[2];static RC_ctrl_t rc;
static uint32_t now, wheel_feedback_tick[2],wheel_feedback_count[2],close_calls,enable_calls,speed_calls;
extern volatile uint32_t wheel_test_started;
static uint32_t queries[2];
static bool applied,restored,apply_ok=true;
static bool online=true,tx_ok=true;
static uint8_t wheel_trace_frozen;
static uint8_t wheel_tx_phase;
static uint32_t wheel_tx_errors_at_exit,wheel_monitor_tx_errors;
uint32_t HAL_GetTick(void){return now;}
uint32_t __get_PRIMASK(void){return 0;}
void __disable_irq(void){}
void __set_PRIMASK(uint32_t v){(void)v;}
const RC_ctrl_t*get_remote_control_point(void){return &rc;}
uint8_t remote_control_is_online(void){return online;}
static void wheel_status_tick(void){}
static bool wheel_accel_apply_for_drive(void){applied=true;return apply_ok;}
static bool wheel_accel_restore_after_drive(void){restored=true;return true;}
static bool wheel_pid_apply_for_drive(void){applied=true;return apply_ok;}
static bool wheel_pid_restore_after_drive(void){restored=true;return true;}
static bool wheel_dual_pid_restore(void){return true;}
static bool wheel_test_send(uint16_t id,uint8_t*b){
 assert(id==0x141 || id==0x143);
 if(b[0]==0x88){assert(id==0x140U+WHEEL_TEST_MOTOR_ID && (!(WHEEL_PID_TUNING_TEST || WHEEL_ACCEL_TUNING_TEST) || applied));enable_calls++;}
 else if(b[0]==0xA2){
  assert(id==0x140U+WHEEL_TEST_MOTOR_ID && b[1]==0 && b[2]==64 && b[3]==0);
  int32_t speed;memcpy(&speed,b+4,4);uint32_t elapsed=now-wheel_test_started;
  int32_t expected=elapsed<WHEEL_TEST_RAMP_MS ? (int32_t)((int64_t)WHEEL_TEST_SPEED_CENTIDPS*elapsed/WHEEL_TEST_RAMP_MS) : WHEEL_TEST_SPEED_CENTIDPS;
  assert(speed==expected);
  if(WHEEL_TEST_SPEED_CENTIDPS<0) assert(speed<=0 && speed>=WHEEL_TEST_SPEED_CENTIDPS);
  else assert(speed>=0 && speed<=WHEEL_TEST_SPEED_CENTIDPS);
  speed_calls++;
 }else {assert(b[0]==0x80 || b[0]==0x9C);if(b[0]==0x80)close_calls++;else queries[id==0x143]++;}
 return tx_ok;
}
'''+s[start:end]+fn('static void wheel_test_stop')+fn('static void wheel_drive_tick')+r'''
static void setup(void){
 now=1000;applied=restored=false;apply_ok=true;online=true;tx_ok=true;wheel_test_state=wheel_test_reason=0;wheel_test_consumed=false;wheel_test_last=0;
 wheel_trace_frozen=0;wheel_test_speed_latch=wheel_test_travel_latch=0;wheel_test_travel_counts=0;
 wheel_test_started=wheel_test_exit_elapsed=0;close_calls=enable_calls=speed_calls=0;
 for(unsigned i=0;i<2;i++){motor_chassis[i].speed_rpm=0;wheel_feedback_count[i]=1;wheel_feedback_tick[i]=now;wheel_test_peak_speed[i]=0;}
 rc.rc.s[1]=3;wheel_drive_tick();assert(wheel_test_state==0 && enable_calls==0);
 rc.rc.s[1]=1;wheel_drive_tick();assert(wheel_test_state==1);
 rc.rc.s[1]=3;wheel_drive_tick();assert(wheel_test_state==2 && enable_calls==1 && speed_calls>=1);
}
int main(void){
 setup();
 for(now=1020;now<3000;now+=20){wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;motor_chassis[WHEEL_TEST_INDEX].speed_rpm=WHEEL_TEST_SPEED_CENTIDPS/100;wheel_drive_tick();assert(wheel_test_state==2);}
 wheel_drive_tick();assert(wheel_test_state==3 && wheel_test_reason==0 && wheel_test_exit_elapsed==2000 && close_calls==4);
 assert(queries[0]>0 && queries[1]>0 && wheel_trace_frozen && restored==(WHEEL_PID_TUNING_TEST || WHEEL_ACCEL_TUNING_TEST));
 assert(speed_calls>30);
 uint32_t before=enable_calls;rc.rc.s[1]=1;wheel_drive_tick();rc.rc.s[1]=3;wheel_drive_tick();assert(enable_calls==before);
 setup();online=false;wheel_drive_tick();assert(wheel_test_state==3 && wheel_test_reason==1);
 setup();rc.rc.s[1]=1;wheel_drive_tick();assert(wheel_test_reason==5 && wheel_test_state==3);
 setup();now+=101;wheel_drive_tick();assert(wheel_test_reason==2);
 setup();motor_chassis[WHEEL_TEST_INDEX].speed_rpm=76;wheel_drive_tick();assert(wheel_test_reason==3);
 setup();motor_chassis[WHEEL_TEST_INDEX].speed_rpm=-76;wheel_drive_tick();assert(wheel_test_reason==3);
 setup();motor_chassis[1U-WHEEL_TEST_INDEX].speed_rpm=4;wheel_drive_tick();assert(wheel_test_reason==3);
 setup();now+=20;tx_ok=false;wheel_drive_tick();assert(wheel_test_reason==((WHEEL_PID_TUNING_TEST || WHEEL_ACCEL_TUNING_TEST)?10:4) && wheel_test_state==3 && !restored);
 setup();
 uint8_t high[8]={0xA2,0,0,0,76,0,0,0},low[8]={0x9C,0,0,0,45,0,0,0};
 wheel_test_observe(WHEEL_TEST_INDEX,high);wheel_test_observe(WHEEL_TEST_INDEX,low);
 assert(wheel_test_speed_latch==(1U<<WHEEL_TEST_INDEX) && wheel_test_peak_speed[WHEEL_TEST_INDEX]==76);
 wheel_drive_tick();assert(wheel_test_reason==3);
 setup();uint8_t travel[8]={0x9C,0,0,0,45,0,0x56,0x55};
 wheel_test_last_encoder=0;wheel_test_observe(WHEEL_TEST_INDEX,travel);
 assert(wheel_test_travel_latch && wheel_test_travel_counts==21846);
 wheel_drive_tick();assert(wheel_test_reason==6);
 setup();uint8_t reverse[8]={0x9C,0,0,0,0xD3,0xFF,0xAA,0xAA};
 wheel_test_last_encoder=0;wheel_test_observe(WHEEL_TEST_INDEX,reverse);
 assert(wheel_test_travel_latch && wheel_test_travel_counts==21846);
 wheel_drive_tick();assert(wheel_test_reason==6);
 puts("PASS: actual selected-wheel-only bounded speed/current packets, stop-first arming, 2s exit, one-shot, RC stop/loss, stale feedback, both-wheel overspeed and TX fault");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8')
 exe=p/'test.exe'
 for motor_id in [1,3]:
  subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-std=c99','-Wall','-Wextra','-Werror','-DWHEEL_DUAL_TEST=0','-DWHEEL_TEST_MOTOR_ID='+str(motor_id),'-I'+str(root/'application'),str(p/'test.c'),'-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
