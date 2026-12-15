"""Exercise actual closed-state acceleration RAM probe."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1]
s=(root/'application/CAN_receive.c').read_text(encoding='gbk')
a=s.index('volatile uint8_t wheel_accel_probe_state');b=s.index('/* Dual-wheel bench path:',a)
f=s.index('static bool wheel_pid_equal');brace=s.index('{',f);end=s.index('\n}',brace)+2
source=s[f:end]+s[a:b]
code=r'''#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <assert.h>
#include <string.h>
typedef struct {struct {uint8_t s[2];}rc;}RC_ctrl_t;
typedef struct {int16_t speed_rpm;}M;
static RC_ctrl_t rc;static M motor_chassis[2];
static uint32_t now,wheel_feedback_count[2],wheel_feedback_tick[2],wheel_acceleration_count[2];
static uint8_t wheel_acceleration_raw[2][8],wheel_trace_frozen;
static uint8_t actual[8]={0x33,0,0,0,0,0,0,0};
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
 assert(id==0x141 && (b[0]==0x33 || b[0]==0x34));
 if(b[0]==0x33){
  read_calls++;if(mode==3 && read_calls==2)return true;
  memcpy(wheel_acceleration_raw[0],actual,8);wheel_acceleration_count[0]++;return true;
 }
 writes++;for(unsigned i=1;i<8;i++)if(i!=4)assert(b[i]==0);
 assert(b[4]==60 || b[4]==0);
 if(mode==4 && b[4]==0)return false;
 if(!(mode==5 && b[4]==60)){memcpy(actual,b,8);actual[0]=0x33;}
 if(mode==2 && b[4]==60)return false;
 if(mode==6 && b[4]==60)online=false;
 return true;
}
'''+source+r'''
static void reset(unsigned m){
 now=1000;online=true;mode=m;writes=closes=read_calls=0;actual[4]=0;
 wheel_accel_probe_state=wheel_accel_probe_reason=wheel_accel_restore_required=0;
 wheel_accel_probe_consumed=false;wheel_trace_frozen=0;
 for(unsigned i=0;i<2;i++){wheel_feedback_count[i]=1;wheel_feedback_tick[i]=now;motor_chassis[i].speed_rpm=0;}
 rc.rc.s[1]=3;wheel_accel_probe_tick();assert(writes==0);
 rc.rc.s[1]=1;wheel_accel_probe_tick();assert(wheel_accel_probe_state==1);
}
static void run(void){rc.rc.s[1]=3;wheel_accel_probe_tick();assert(wheel_accel_probe_state==5 && wheel_trace_frozen);}
int main(void){
 reset(0);run();assert(writes==2 && closes==4 && actual[4]==0 && wheel_accel_probe_reason==0 && !wheel_accel_restore_required);
 assert(wheel_accel_before[4]==0 && wheel_accel_trial[4]==60 && wheel_accel_restored[4]==0);
 wheel_accel_probe_tick();assert(writes==2);
 reset(0);actual[4]=1;run();assert(writes==0 && wheel_accel_probe_reason==8);
 reset(2);run();assert(actual[4]==0 && wheel_accel_probe_reason==4 && !wheel_accel_restore_required);
 reset(3);run();assert(actual[4]==0 && wheel_accel_probe_reason==7 && !wheel_accel_restore_required);
 reset(4);run();assert(actual[4]==60 && wheel_accel_restore_required && wheel_accel_probe_reason==10 && writes==4);
 reset(5);run();assert(actual[4]==0 && wheel_accel_probe_reason==9 && !wheel_accel_restore_required);
 reset(6);run();assert(actual[4]==0 && wheel_accel_probe_reason==1 && !wheel_accel_restore_required);
 reset(0);rc.rc.s[1]=3;assert(wheel_accel_apply_for_drive());
 assert(actual[4]==60 && wheel_accel_restore_required);
 assert(wheel_accel_restore_after_drive() && actual[4]==0 && !wheel_accel_restore_required);
 reset(2);rc.rc.s[1]=3;assert(!wheel_accel_apply_for_drive());
 assert(wheel_accel_restore_after_drive() && actual[4]==0);
 reset(3);rc.rc.s[1]=3;assert(!wheel_accel_apply_for_drive());
 assert(wheel_accel_restore_after_drive() && actual[4]==0);
 reset(0);actual[4]=1;rc.rc.s[1]=3;assert(!wheel_accel_apply_for_drive() && writes==0);
 reset(4);rc.rc.s[1]=3;assert(wheel_accel_apply_for_drive());
 assert(!wheel_accel_restore_after_drive() && wheel_accel_restore_required && wheel_accel_probe_reason==10);
 puts("PASS: actual acceleration 0->60->0 RAM-only readback/rollback, no-motion opcode whitelist, one-shot, baseline guard and fault recovery");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-std=c99','-Wall','-Wextra','-Werror',str(p/'test.c'),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
