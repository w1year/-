"""Exercise actual dual drive and per-wheel RAM rollback without hardware."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1]
s=(root/'application/CAN_receive.c').read_text(encoding='gbk')
def fn(name):
 a=s.index(name);b=s.index('{',a);n=1;i=b+1
 while n:
  n+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[a:i]
a=s.index('volatile uint8_t wheel_test_state, wheel_test_reason;');b=s.index('static bool wheel_accel_apply_for_drive(void);',a)
c=s.index('volatile uint8_t wheel_dual_pid_before');d=s.index('void wheel_feedback_monitor_tick(void)',c)
code=r'''#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <string.h>
#include <stdio.h>
#include "dm_config.h"
typedef struct {struct{uint8_t s[2];}rc;} RC_ctrl_t;
typedef struct {int16_t speed_rpm;uint16_t ecd;} M;
static M motor_chassis[2];static RC_ctrl_t rc;
static uint32_t now,wheel_feedback_count[2],wheel_feedback_tick[2],wheel_compat_pid_count[2];
static uint8_t wheel_compat_pid_raw[2][8],wheel_trace_frozen;
static uint8_t wheel_tx_phase;
static uint32_t wheel_tx_errors_at_start,wheel_tx_errors_at_exit,wheel_monitor_tx_errors;
static uint8_t actual[2][8];static unsigned enables[2],closes[2],speeds[2],queries[2],mode;
static bool online=true,tx_ok=true,leg_ready=true;
bool leg_wheel_bench_ready(void){return leg_ready;}
extern volatile uint32_t wheel_test_started;
uint32_t HAL_GetTick(void){return now;}
void osDelay(unsigned ms){now+=ms;}
uint32_t __get_PRIMASK(void){return 0;}void __disable_irq(void){}void __set_PRIMASK(uint32_t x){(void)x;}
uint8_t remote_control_is_online(void){return online;}
const RC_ctrl_t*get_remote_control_point(void){return &rc;}
static void wheel_status_tick(void){}
static void wheel_test_stop(uint8_t reason);
static bool wheel_accel_restore_after_drive(void){return true;}
static bool wheel_pid_restore_after_drive(void){return true;}
static bool wheel_test_send(uint16_t id,uint8_t *b){
 assert(id==0x141 || id==0x143);unsigned i=id==0x143;
 if(b[0]==0x80){closes[i]++;return true;}
 if(!tx_ok)return false;
 if(b[0]==0x30){memcpy(wheel_compat_pid_raw[i],actual[i],8);wheel_compat_pid_count[i]++;return true;}
 if(b[0]==0x31){
  assert(b[4]==WHEEL_PID_TRIAL_KP || b[4]==50);
  if(mode==2 && i==0 && b[4]==50)return false;
  memcpy(actual[i],b,8);actual[i][0]=0x30;
  if(mode==1 && i==1 && b[4]==WHEEL_PID_TRIAL_KP)return false;
  if(mode==5 && i==1 && b[4]==WHEEL_PID_TRIAL_KP)leg_ready=false;
  if(mode==3 && i==1 && b[4]==WHEEL_PID_TRIAL_KP)online=false;
  return true;
 }
 if(b[0]==0x88 && mode==4 && i==1)return false;
 if(b[0]==0x88){assert(actual[0][4]==250 && actual[1][4]==250);enables[i]++;return true;}
 if(b[0]==0xA2){
  int32_t v;memcpy(&v,b+4,4);uint32_t t=now-wheel_test_started;
  int32_t expected=t<WHEEL_TEST_RAMP_MS ? (int32_t)((int64_t)WHEEL_TEST_SPEED_CENTIDPS*t/WHEEL_TEST_RAMP_MS) : WHEEL_TEST_SPEED_CENTIDPS;
  if(i)expected=-expected;
  assert(v==expected && b[2]==64 && b[3]==0);speeds[i]++;return true;
 }
 assert(b[0]==0x9C);queries[i]++;return true;
}
'''+s[a:b]+fn('static bool wheel_pid_equal')+s[c:d]+fn('static void wheel_test_stop')+r'''
static void reset(unsigned m){
 mode=m;now=1000;online=tx_ok=leg_ready=true;wheel_trace_frozen=0;wheel_test_state=wheel_test_reason=0;
 wheel_test_consumed=false;wheel_test_last=0;wheel_dual_restore_mask=0;
 uint8_t base[8]={0x30,0,100,100,50,40,50,50};
 for(unsigned i=0;i<2;i++){
  memcpy(actual[i],base,8);wheel_feedback_count[i]=1;wheel_feedback_tick[i]=now;
  motor_chassis[i].speed_rpm=0;motor_chassis[i].ecd=0;
  enables[i]=closes[i]=speeds[i]=queries[i]=0;
 }
 rc.rc.s[1]=3;wheel_dual_drive_tick();assert(!enables[0] && !enables[1]);
 rc.rc.s[1]=1;wheel_dual_drive_tick();assert(wheel_test_state==1);
}
static void start(void){rc.rc.s[1]=3;wheel_dual_drive_tick();}
static void restored(void){assert(!wheel_dual_restore_mask && actual[0][4]==50 && actual[1][4]==50 && actual[0][5]==40 && actual[1][5]==40);}
int main(void){
 reset(0);start();assert(wheel_test_state==2 && enables[0]==1 && enables[1]==1);
 for(now=1020;now<3000;now+=20){
  wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;
  motor_chassis[0].speed_rpm=WHEEL_TEST_SPEED_CENTIDPS/100;motor_chassis[1].speed_rpm=-WHEEL_TEST_SPEED_CENTIDPS/100;
  wheel_dual_drive_tick();assert(wheel_test_state==2);
 }
 wheel_dual_drive_tick();assert(wheel_test_state==3 && wheel_test_reason==0 && closes[0]==2 && closes[1]==2);restored();
 assert(speeds[0]>50 && speeds[0]==speeds[1] && queries[0]==queries[1]);
 rc.rc.s[1]=1;wheel_dual_drive_tick();rc.rc.s[1]=3;wheel_dual_drive_tick();assert(enables[0]==1 && enables[1]==1);
 for(unsigned i=0;i<2;i++){
  reset(0);start();uint8_t high[8]={0x9C,0,0,0,76,0,0,0};wheel_test_observe(i,high);
  wheel_dual_drive_tick();assert(wheel_test_reason==3);restored();
  reset(0);start();uint8_t travel[8]={0x9C,0,0,0,0,0,0x56,0x55};wheel_test_observe(i,travel);
  assert(wheel_dual_travel_counts[i]==21846);wheel_dual_drive_tick();assert(wheel_test_reason==6);restored();
  reset(0);start();now+=101;wheel_feedback_tick[1-i]=now;wheel_dual_drive_tick();assert(wheel_test_reason==2);restored();
 }
 reset(0);start();online=false;wheel_dual_drive_tick();assert(wheel_test_reason==1);restored();
 reset(0);start();rc.rc.s[1]=1;wheel_dual_drive_tick();assert(wheel_test_reason==5);restored();
 reset(1);start();assert(wheel_test_reason==7 && !enables[0] && !enables[1]);restored();
 reset(4);start();assert(wheel_test_reason==4 && closes[0]==2 && closes[1]==2);restored();
 reset(2);start();now=3000;wheel_dual_drive_tick();assert(wheel_test_reason==10 && wheel_dual_restore_mask==1 && actual[1][4]==50);
 reset(3);start();assert(wheel_test_reason==1 && !enables[0] && !enables[1]);restored();
 reset(0);actual[1][4]=51;start();assert(wheel_test_reason==7 && actual[0][4]==50 && !enables[0] && !enables[1] && !wheel_dual_restore_mask);
 reset(0);start();now+=20;tx_ok=false;wheel_dual_drive_tick();assert(wheel_test_reason==10 && closes[0]==2 && closes[1]==2 && wheel_dual_restore_mask==3);
 if(DM_WHEEL_JOINT_TEST){
 reset(0);leg_ready=false;start();assert(wheel_test_state==1 && !enables[0] && !enables[1] && actual[0][4]==50);
 leg_ready=true;start();assert(wheel_test_state==2);leg_ready=false;wheel_dual_drive_tick();assert(wheel_test_reason==8);restored();
 reset(5);start();assert(wheel_test_reason==8 && !enables[0] && !enables[1]);restored();
 }
 puts("PASS: actual dual opposite signed ramp, per-wheel overspeed/travel/feedback, RC stop/loss, second-write uncertainty rollback, independent restoration despite other failure, baseline guard, one-shot, TX-fault closes both");
}
'''
code=code.replace('#include "dm_config.h"','#include "dm_config.h"\nbool send_9025motor_off_command(uint8_t id);')
code=code.replace('int main(void){','bool send_9025motor_off_command(uint8_t id){uint8_t b[8]={0x80};return wheel_test_send(0x140U+id,b);}\nint main(void){',1)
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-DWHEEL_PID_TUNING_TEST=1','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-variable','-I'+str(root/'application'),str(p/'test.c'),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
