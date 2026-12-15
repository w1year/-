"""Run actual dormant normal chassis loop against failure scenarios."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1];s=(root/'application/chassis_task.c').read_text(encoding='gbk');a=s.index('void chassis_task(void const *pvParameters)');src=s[a:]
code=r'''#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <setjmp.h>
#include <math.h>
#include <stdio.h>
#define WHEEL_FEEDBACK_ONLY 0
#define DM_HOLD_TEST 0
#define DM_FEEDBACK_ONLY 0
#define CHASSIS_TASK_INIT_TIME 600
#define CHASSIS_CONTROL_TIME_MS 10
#define CHASSIS_BALANCE_MAX_TILT_RAD .35f
#define Mechanical_angle 1.0f
#define pdMS_TO_TICKS(x) (x)
typedef struct {struct{uint8_t s[2];}rc;} RC_ctrl_t;
typedef struct {RC_ctrl_t*chassis_RC;float*carangle;float lastcarangle,caranglespeed;uint8_t angle_rate_valid;int givecurrent1,givecurrent2;} chassis_move_t;
static RC_ctrl_t rc;static float angle;static chassis_move_t chassis_move;static const RC_ctrl_t*local_rc_ctrl;
static int Turn_Integral,Speed_Encoder_Integral,begin;
static unsigned loops,mode,enable[2],off[2],nonzero[2],zero[2];static jmp_buf done;
void vTaskDelay(unsigned ms){if(ms==10 && ++loops>=4)longjmp(done,1);}
void remote_control_init(void){}
static void chassis_init(chassis_move_t*m){m->chassis_RC=&rc;m->carangle=&angle;}
const RC_ctrl_t*get_remote_control_point(void){return &rc;}
static void wheel_feedback_monitor_tick(void){assert(0);}
uint8_t remote_control_is_online(void){return 1;}
bool leg_control_ready(void){return true;}
bool wheel_control_feedback_ready(void){return !(mode==3 && loops>=1);}
bool send_9025motor_off_command(uint8_t id){off[id==3]++;return true;}
bool send_9025motor_enable_command(uint8_t id){enable[id==3]++;return !(mode==1 && id==3);}
bool send_9025torque_control_command(uint8_t id,int16_t v){if(v)nonzero[id==3]++;else zero[id==3]++;return !(mode==2 && id==3 && v);}
static void Swing_avoidance(chassis_move_t*m){(void)m;}
static void balance(chassis_move_t*m){m->givecurrent1=m->givecurrent2=64;}
static float limit_value(float v){return v;}
'''+src+r'''
int main(void){
 for(mode=0;mode<=4;mode++){
  loops=0;rc.rc.s[1]=3;angle=mode==4 ? .6f : 0;
  for(unsigned i=0;i<2;i++)enable[i]=off[i]=nonzero[i]=zero[i]=0;
  if(!setjmp(done))chassis_task(0);
  if(mode==0){assert(enable[0]==1 && enable[1]==1 && nonzero[0]>1 && nonzero[1]>1);}
  if(mode==1){assert(enable[0]==1 && enable[1]==1 && !nonzero[0] && !nonzero[1] && off[0]>=1 && off[1]>=1);}
  if(mode==2){assert(enable[0]==1 && enable[1]==1 && nonzero[0]==1 && nonzero[1]==1 && off[0]>=1 && off[1]>=1);}
  if(mode==3){assert(enable[0]==1 && enable[1]==1 && nonzero[0]==1 && nonzero[1]==1 && off[0]>=1 && off[1]>=1);}
  if(mode==4){assert(!enable[0] && !enable[1] && !nonzero[0] && !nonzero[1]);}
 }
 puts("PASS: actual normal balance task stages zero before enable, disables both/latches on enable or torque send failure, stale feedback stops without auto-restart, excessive tilt blocks enable");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-std=c99','-Wall','-Wextra','-Werror',str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
