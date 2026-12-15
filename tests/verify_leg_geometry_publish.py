"""Exercise actual FK publication while the wheel readiness reader interleaves."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1];s=(root/'application/Leg_control_task.c').read_text(encoding='utf-8')
def fn(name):
 a=s.index(name);b=s.index('{',a);n=1;i=b+1
 while n:n+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[a:i]
code=r'''#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#define M_PI 3.14159265358979323846
#define DM_WHEEL_JOINT_TEST 1
#define DM_WHEEL_HOLD_SETTLE_MS 500U
#define DM_FEEDBACK_TIMEOUT_MS 100U
#define DM_HEIGHT_TEST 0
#define DM_HEIGHT_RAMP_MS 4000U
#define DM_HEIGHT_TEST_DELTA_MM (-5.0f)
#define DM_HOLD_MAX_ERROR_RAD .05f
typedef struct {struct{uint8_t s[2];}rc;} RC;
typedef struct {float position;} dm_feedback_t;
static RC rc={.rc.s={1,3}};
static struct {float Reality_left_angle,Reality_left_length,Reality_left_heigth,Reality_right_angle,Reality_right_length,Reality_right_heigth,car_angle,car_heigth;float *chassis_INS_angle;RC *chassis_RC;} leg_move;
static volatile bool leg_geometry_valid=true;
static volatile uint32_t leg_geometry_tick=400;
static uint32_t leg_bench_not_ready_mask,now=500,hold_started=0;
static bool hold_active=true,hold_fault=false;
static unsigned dm_hold_state=2,dm_height_phase=0,mode,calls,irq;
static float dm_height_offset_mm,hold_target[4]={.5,.5,.5,.5},joint_feedback[4]={42,42,42,42};
uint32_t HAL_GetTick(void){return now;}
uint32_t __get_PRIMASK(void){return irq;}void __disable_irq(void){irq=1;}void __set_PRIMASK(uint32_t x){irq=x;}
uint8_t remote_control_is_online(void){return 1;}
bool dm_feedback_ready(bool enabled){(void)enabled;return true;}
bool dm_feedback_read(unsigned i,dm_feedback_t*f){(void)i;f->position=.5f;return mode!=2;}
float dm_joint_position(unsigned i,float p){(void)i;return p;}
bool leg_wheel_bench_ready(void);
void compute_leg(float a,float b,double*x,double*y,double*z){
 (void)a;(void)b;calls++;assert(!irq);assert(leg_geometry_valid && leg_geometry_tick==400);
 assert(joint_feedback[0]==42 && leg_move.car_heigth==999);
 assert(leg_wheel_bench_ready());
 *x=M_PI/2;*y=200;*z=mode==1 ? NAN : 200;
}
'''+fn('void compute_leg_position(void)')+fn('bool leg_wheel_bench_ready(void)')+r'''
int main(void){
 float angle[3]={0};leg_move.chassis_INS_angle=angle;leg_move.chassis_RC=&rc;leg_move.car_heigth=999;
 compute_leg_position();assert(calls==2 && !irq && leg_geometry_valid && leg_geometry_tick==500 && leg_move.car_heigth==200 && joint_feedback[0]==.5f);
 assert(leg_wheel_bench_ready());now=601;assert(!leg_wheel_bench_ready() && (leg_bench_not_ready_mask&256));
 now=500;leg_geometry_tick=400;leg_move.car_heigth=999;for(unsigned i=0;i<4;i++)joint_feedback[i]=42;
 mode=1;compute_leg_position();assert(!leg_geometry_valid && leg_move.car_heigth==999);
 leg_geometry_valid=true;mode=2;compute_leg_position();assert(!leg_geometry_valid);
 puts("PASS: actual wheel reader remains ready during unfinished FK, previous snapshot unchanged, atomic completed publish, real invalid FK/missing feedback invalidate, 100ms geometry expiry stops readiness");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-std=c99','-Wall','-Wextra','-Werror',str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
