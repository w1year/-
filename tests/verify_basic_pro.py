"""Exercise the real continuous basic pro controller without any hardware."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1]
code=r"""#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dm_config.h"
typedef struct {struct {int16_t ch[5];uint8_t s[2];}rc;} RC_ctrl_t;
typedef struct {int16_t speed_rpm;} M;
typedef struct {const RC_ctrl_t*chassis_RC;const float*carangle,*chassis_gyro_data,*chassis_INS_angle;const M*motomeasure1,*motomeasure2;int givecurrent1,givecurrent2;} chassis_move_t;
volatile uint8_t INS_calibration_state=2,basic_pro_leg_stop_request;
volatile uint32_t INS_sample_count=1,INS_sample_tick,leg_bench_not_ready_mask;
volatile uint8_t wheel_diag_raw[2][7][8];
static uint32_t now;static RC_ctrl_t rc;static float angle,gyro[3],angles[3];static M motors[2];
static bool online=true,leg_ready=true,wheels_ready=true;
static unsigned on[2],off[2],writes[2],polls,diagpolls,freeze,fail_enable,fail_torque;
static int16_t last[2];
uint32_t HAL_GetTick(void){return now;}
uint8_t remote_control_is_online(void){return online;}
bool leg_wheel_bench_ready(void){return leg_ready;}
bool wheel_control_feedback_ready(void){return wheels_ready;}
bool send_9025motor_off_command(uint8_t id){off[id==3]++;return true;}
bool send_9025motor_enable_command(uint8_t id){unsigned i=id==3;assert(writes[0] && writes[1] && last[0]==0 && last[1]==0);on[i]++;return !(fail_enable && i);}
bool send_9025torque_control_command(uint8_t id,int16_t v){unsigned i=id==3;assert(v>=-2048 && v<=2048);last[i]=v;writes[i]++;return !(fail_torque && i && v);}
void wheel_feedback_monitor_tick(void){polls++;}
void wheel_basic_status_poll(void){diagpolls++;}
void wheel_basic_trace_begin(void){}void wheel_basic_trace_freeze(void){freeze++;}
#include "basic_pro_controller.h"
static chassis_move_t m;
static void setup(void){
 now=1000;memset(&rc,0,sizeof rc);rc.rc.s[1]=1;angle=BASIC_PRO_NEUTRAL_DEG/57.295779513f;
 memset(gyro,0,sizeof gyro);memset(angles,0,sizeof angles);memset(motors,0,sizeof motors);
 memset(on,0,sizeof on);memset(off,0,sizeof off);memset(writes,0,sizeof writes);memset(last,0,sizeof last);
 polls=diagpolls=freeze=0;fail_enable=fail_torque=0;online=leg_ready=wheels_ready=true;INS_calibration_state=2;INS_sample_count=1;INS_sample_tick=now;
 basic_pro_state=0;basic_pro_armed=false;basic_pro_leg_stop_request=0;basic_pro_trim=0;basic_pro_neutral_deg=BASIC_PRO_NEUTRAL_DEG;
 basic_pro_reset_integrators();basic_pro_run_count=0;
 m=(chassis_move_t){&rc,&angle,gyro,angles,&motors[0],&motors[1],0,0};
 basic_pro_tick(&m);rc.rc.s[1]=3;
}
static void tick(void){now+=10;INS_sample_tick=now;basic_pro_tick(&m);}
int main(void){
 setup();tick();assert(basic_pro_state==2 && on[0]==1 && on[1]==1);
 for(unsigned i=0;i<3000;i++)tick();assert(basic_pro_state==2 && on[0]==1 && polls==1 && !off[0] && !off[1] && diagpolls>100); /* 30s, no 2/8/14s exit */
 angle=-.05f;tick();assert(last[0]>0 && last[1]<0 && basic_pro_diag[11]>0);
 angle=.05f;tick();assert(last[0]<0 && last[1]>0);
 setup();tick();gyro[1]=.1f;tick();assert(fabsf(basic_pro_diag[11]+BASIC_PRO_BALANCE_D*.1f)<.01f);assert(last[0]<0 && last[1]>0);gyro[1]=-.1f;tick();assert(last[0]>0 && last[1]<0);
 setup();tick();motors[0].speed_rpm=50;motors[1].speed_rpm=-50;for(unsigned i=0;i<100;i++)tick();assert(basic_pro_diag[6]>0 && basic_pro_diag[13]>0);
 rc.rc.ch[1]=660;motors[0].speed_rpm=50;motors[1].speed_rpm=-50;for(unsigned i=0;i<1000;i++)tick();assert(basic_pro_diag[5]==BASIC_PRO_MAX_SPEED_TARGET_DPS && fabsf(basic_pro_diag[6])<=fabsf(BASIC_PRO_BALANCE_P)*BASIC_PRO_MAX_ABS_LEAN_DEG);

 /* Release from saturation must not remove hundreds of raw units at once. */
 float prev=basic_pro_diag[6];rc.rc.ch[1]=0;motors[0].speed_rpm=motors[1].speed_rpm=0;
 tick();assert(fabsf(basic_pro_diag[6]-prev)<=fabsf(BASIC_PRO_BALANCE_P)*BASIC_PRO_RELEASE_LEAN_SLEW*.01f+.01f && basic_pro_diag[5]==0);
 for(unsigned i=0;i<300;i++){prev=basic_pro_diag[6];tick();assert(fabsf(basic_pro_diag[6]-prev)<=fabsf(BASIC_PRO_BALANCE_P)*BASIC_PRO_RELEASE_LEAN_SLEW*.01f+.01f);}
 assert(basic_pro_diag[5]==0 && fabsf(basic_pro_diag[6])<1);
 /* Both directions: moving feedback must eventually request a braking lean. */
 for(int direction=-1;direction<=1;direction+=2){
  setup();tick();rc.rc.ch[1]=direction*66;
  for(unsigned i=0;i<100;i++)tick();assert(fabsf(fabsf(basic_pro_diag[5])-BASIC_PRO_MAX_SPEED_TARGET_DPS*(56.0f/650.0f)*(1.6f-.6f*56.0f/650.0f))<.01f);
  assert(basic_pro_diag[6]*direction<0);
  rc.rc.ch[1]=0;motors[0].speed_rpm=direction*50;motors[1].speed_rpm=-direction*50;
  for(unsigned i=0;i<100;i++){prev=basic_pro_diag[6];tick();assert(fabsf(basic_pro_diag[6]-prev)<=fabsf(BASIC_PRO_BALANCE_P)*BASIC_PRO_RELEASE_LEAN_SLEW*.01f+.01f);}
  assert(basic_pro_diag[5]==0 && basic_pro_diag[6]*direction>0);
 }
 setup();tick();
 rc.rc.ch[0]=660;tick();assert(basic_pro_diag[7]>0);
 rc.rc.ch[0]=0;gyro[2]=0;tick();assert(basic_pro_yaw_integral==0 && basic_pro_diag[7]==0);
 rc.rc.ch[4]=660;for(unsigned i=0;i<400;i++)tick();assert(fabsf(basic_pro_diag[15]-3)<.01f);
 setup();tick();angle=.7f;tick();assert(last[0]>=-2048 && last[1]<=2048 && basic_pro_state==2); /* lift tilt below 45 does not cut */
 angle=1.0f;tick();assert(basic_pro_state==3 && basic_pro_stop_reason==7 && basic_pro_leg_stop_request);
 angle=0;tick();assert(basic_pro_state==3);rc.rc.s[1]=1;tick();assert(!basic_pro_leg_stop_request);rc.rc.s[1]=3;tick();assert(basic_pro_state==2 && basic_pro_run_count==2);
 for(unsigned scenario=0;scenario<7;scenario++){
  setup();tick();angle=-.03f;
  if(scenario==0)online=false;if(scenario==1)leg_ready=false;if(scenario==2)wheels_ready=false;
  if(scenario==3)INS_calibration_state=3;if(scenario==4)angle=NAN;if(scenario==5)fail_torque=1;
  if(scenario==6){now+=100;basic_pro_tick(&m);}else tick();
  assert(basic_pro_state==3 && off[0] && off[1] && freeze);
 }
 setup();INS_calibration_state=1;tick();assert(basic_pro_state==1 && !on[0] && !on[1]);
 setup();fail_enable=1;tick();assert(basic_pro_stop_reason==8 && off[0] && off[1]);
 setup();tick();motors[0].speed_rpm=1201;for(unsigned i=0;i<12;i++)tick();assert(basic_pro_stop_reason==9);
 setup();tick();rc.rc.s[1]=1;tick();assert(basic_pro_stop_reason==1 && basic_pro_state==0 && !basic_pro_leg_stop_request);
 /* Single attitude output, bounded angle request, and no hidden pulse. */
 setup();tick();rc.rc.ch[1]=200;angle=-4.0f/57.295779513f;
 for(unsigned i=0;i<200;i++){
  tick();assert(basic_pro_state==2 && basic_pro_cascade_diag[0]>=BASIC_PRO_MIN_LEAN_DEG-.0001f && basic_pro_cascade_diag[0]<=BASIC_PRO_MAX_LEAN_DEG+.0001f);
  assert(fabsf(basic_pro_cascade_diag[5]-(basic_pro_diag[11]+basic_pro_diag[6]))<.01f);
  assert(fabsf(basic_pro_cascade_diag[1]-basic_pro_neutral_deg-basic_pro_cascade_diag[0])<.001f);
 }
 for(unsigned i=0;i<400 && basic_pro_state==2;i++)tick();assert(basic_pro_state==3 && basic_pro_stop_reason==10);
 setup();tick();rc.rc.ch[1]=660;motors[0].speed_rpm=10;motors[1].speed_rpm=-10;
 for(unsigned i=0;i<1000;i++)tick();assert(basic_pro_state==2 && basic_pro_cascade_diag[0]<-5.9f && basic_pro_cascade_diag[0]>=-6.0001f);
 setup();tick();rc.rc.ch[1]=-660;motors[0].speed_rpm=-10;motors[1].speed_rpm=10;
 for(unsigned i=0;i<1000;i++)tick();assert(basic_pro_state==2 && basic_pro_cascade_diag[0]>BASIC_PRO_MAX_LEAN_DEG-.1f && basic_pro_cascade_diag[0]<=BASIC_PRO_MAX_LEAN_DEG+.0001f);
 /* Reversal clears the prior direction integral without bypassing lean slew. */
 setup();tick();rc.rc.ch[1]=330;for(unsigned i=0;i<100;i++)tick();
 basic_pro_speed_integral=-100;float before_reverse=basic_pro_speed_output;
 rc.rc.ch[1]=-330;tick();assert(fabsf(basic_pro_speed_integral)<5 && fabsf(basic_pro_speed_output-before_reverse)<=.0801f);
 /* Incidental steering, heading correction sign, wrap and release reference. */
 setup();tick();rc.rc.ch[0]=57;tick();assert(basic_pro_heading_diag[3]==0 && basic_pro_diag[7]==0);
 angles[0]=-.1f;gyro[2]=-.2f;tick();assert(basic_pro_heading_diag[2]<0 && basic_pro_diag[7]<0 && last[0]<-last[1]);
 angles[0]=.1f;gyro[2]=.2f;tick();assert(basic_pro_diag[7]>0);
 basic_pro_heading_reference=3.13f;angles[0]=-3.13f;gyro[2]=0;tick();assert(basic_pro_heading_diag[2]>0 && basic_pro_heading_diag[2]<2);
 rc.rc.ch[0]=660;tick();assert(basic_pro_heading_diag[3]==-90 && basic_pro_heading_diag[4]==0 && basic_pro_yaw_integral==0);
 rc.rc.ch[0]=0;tick();assert(fabsf(basic_pro_heading_diag[2])<.01f && basic_pro_diag[7]==0);
 setup();tick();angles[0]=NAN;tick();assert(basic_pro_state==3 && basic_pro_stop_reason==6);
 setup();tick();rc.rc.ch[0]=370;tick();assert(fabsf(basic_pro_heading_diag[3]+58.5f)<.01f);
 /* Small deliberate-steering I builds only below saturation and exits smoothly. */
 setup();tick();rc.rc.ch[0]=-660;gyro[2]=50.0f/57.295779513f;
 for(unsigned i=0;i<100;i++)tick();assert(basic_pro_yaw_integral<-70 && basic_pro_yaw_integral>=-BASIC_PRO_STEER_I_LIMIT && basic_pro_diag[7]<-300);
 float old_i=basic_pro_yaw_integral;rc.rc.ch[0]=0;tick();assert(fabsf(basic_pro_yaw_integral-old_i)<=9.01f && basic_pro_diag[7]>0);
 for(unsigned i=0;i<25;i++)tick();assert(basic_pro_yaw_integral==0);gyro[2]=0;tick();assert(basic_pro_diag[7]==0);
 setup();tick();rc.rc.ch[0]=660;for(unsigned i=0;i<100;i++)tick();assert(basic_pro_yaw_integral==0 && basic_pro_diag[7]<=BASIC_PRO_YAW_OUTPUT_LIMIT);
 /* Release from high target: reference reaches zero quickly, lean stays bounded. */
 for(int direction=-1;direction<=1;direction+=2){
  setup();tick();rc.rc.ch[1]=direction*660;motors[0].speed_rpm=direction*180;motors[1].speed_rpm=-direction*180;
  for(unsigned i=0;i<300;i++)tick();assert(fabsf(basic_pro_diag[5])==360);
  rc.rc.ch[1]=0;
  for(unsigned i=0;i<35;i++){float before=basic_pro_speed_output;tick();assert(fabsf(basic_pro_speed_output-before)<=.1601f);}
  assert(basic_pro_diag[5]==0);
  for(unsigned i=0;i<50;i++)tick();assert(basic_pro_speed_output*direction>0);
 }
 /* Enhanced braking is a bounded release phase, never an idle/turning gain. */
 setup();tick();motors[0].speed_rpm=100;motors[1].speed_rpm=-100;rc.rc.ch[0]=330;
 for(unsigned i=0;i<30;i++)tick();assert(!basic_pro_braking);
 rc.rc.ch[0]=0;rc.rc.ch[1]=200;for(unsigned i=0;i<30;i++)tick();rc.rc.ch[1]=0;tick();assert(basic_pro_braking);
 rc.rc.ch[0]=330;tick();assert(!basic_pro_braking);
 rc.rc.ch[0]=0;rc.rc.ch[1]=200;for(unsigned i=0;i<30;i++)tick();rc.rc.ch[1]=0;tick();assert(basic_pro_braking);
 for(unsigned i=0;i<210;i++)tick();assert(!basic_pro_braking);
 rc.rc.ch[1]=200;tick();rc.rc.ch[1]=0;tick();assert(basic_pro_braking);motors[0].speed_rpm=motors[1].speed_rpm=0;
 for(unsigned i=0;i<25;i++)tick();assert(!basic_pro_braking);
 /* Release cannot retain an unmet faster target, nor old drive integral. */
 setup();tick();rc.rc.ch[1]=660;motors[0].speed_rpm=50;motors[1].speed_rpm=-50;for(unsigned i=0;i<100;i++)tick();
 assert(basic_pro_target_speed>300);float release_before=basic_pro_speed_output;
 rc.rc.ch[1]=0;tick();assert(basic_pro_target_speed<50 && basic_pro_target_speed>=0 && fabsf(basic_pro_speed_output-release_before)<=.1601f);
 assert(fabsf(basic_pro_speed_integral)<2);
 /* Match the last startup common torque before normal controller takeover. */
 setup();angle=-15.0f/57.295779513f;tick();for(unsigned i=0;i<40;i++)tick();
 angle=-2.0f/57.295779513f;gyro[1]=.1f;motors[0].speed_rpm=30;motors[1].speed_rpm=-30;
 for(unsigned i=0;i<10;i++)tick();float handoff_before=basic_pro_start_output;tick();
 assert(basic_pro_start_phase==2 && fabsf(basic_pro_cascade_diag[5]-handoff_before)<=36.1f);
 /* Front startup hands control to velocity loop before near-upright coasting. */
 setup();angle=-15.0f/57.295779513f;tick();for(unsigned i=0;i<40;i++)tick();
 angle=-4.0f/57.295779513f;gyro[1]=.1f;motors[0].speed_rpm=180;motors[1].speed_rpm=-180;
 for(unsigned i=0;i<12;i++)tick();assert(basic_pro_state==2 && basic_pro_start_phase==2);
 setup();angle=12.0f/57.295779513f;tick();angle=2.0f/57.295779513f;motors[0].speed_rpm=-180;motors[1].speed_rpm=180;
 for(unsigned i=0;i<12;i++)tick();assert(basic_pro_start_phase==2);
 /* Rear replay: near-upright motion at247dps must capture instead of coasting. */
 setup();angle=11.89f/57.295779513f;tick();for(unsigned i=0;i<50;i++)tick();
 angle=1.65f/57.295779513f;gyro[1]=.01f;motors[0].speed_rpm=-190;motors[1].speed_rpm=305;
 for(unsigned i=0;i<12;i++)tick();assert(basic_pro_state==2 && basic_pro_start_phase==2);
 /* Commands introduced during righting cannot produce a post-handoff launch. */
 setup();angle=12.0f/57.295779513f;tick();rc.rc.ch[1]=-622;
 angle=1.0f/57.295779513f;motors[0].speed_rpm=-300;motors[1].speed_rpm=330;
 for(unsigned i=0;i<12;i++)tick();assert(basic_pro_start_phase==2 && !basic_pro_control_ready && basic_pro_diag[5]==0);
 angle=BASIC_PRO_NEUTRAL_DEG/57.295779513f;motors[0].speed_rpm=motors[1].speed_rpm=0;
 for(unsigned i=0;i<100;i++)tick();assert(!basic_pro_control_ready && basic_pro_diag[5]==0);
 rc.rc.ch[1]=0;rc.rc.ch[3]=300;for(unsigned i=0;i<50;i++)tick();assert(!basic_pro_control_ready);
 rc.rc.ch[3]=0;for(unsigned i=0;i<35;i++)tick();assert(basic_pro_control_ready);
 rc.rc.ch[1]=100;for(unsigned i=0;i<20;i++)tick();assert(basic_pro_diag[5]>0);
 /* Recorded v18 approach must brake before the old overspeed point. */
 setup();angle=11.7f/57.295779513f;tick();
 for(unsigned i=0;i<35;i++)tick();
 angle=7.12f/57.295779513f;gyro[1]=-75.9f/57.295779513f;motors[0].speed_rpm=-280;motors[1].speed_rpm=280;tick();
 assert(basic_pro_start_phase==1 && last[0]>0 && last[1]<0); /* brake reverse motion */
 /* Front approach replay: reduce acceleration near speed limit, retain braking. */
 setup();angle=-15.4f/57.295779513f;tick();for(unsigned i=0;i<35;i++)tick();
 angle=-11.83f/57.295779513f;gyro[1]=48.17f/57.295779513f;motors[0].speed_rpm=250;motors[1].speed_rpm=-280;tick();
 assert(basic_pro_start_front && basic_pro_start_phase==1 && last[0]>=0 && last[0]<500);
 angle=-8.0f/57.295779513f;gyro[1]=60.0f/57.295779513f;tick();assert(last[0]<0); /* full PD braking */
 /* Front yaw damping preserves total torque budget and rear speed guard. */
 setup();angle=-15.0f/57.295779513f;tick();gyro[2]=.5f;for(unsigned i=0;i<45;i++)tick();
 assert(last[0]+last[1]>0 && fabsf(last[0])<=1024 && fabsf(last[1])<=1024);
 motors[0].speed_rpm=400;motors[1].speed_rpm=-400;tick();assert(basic_pro_state==2);
 setup();angle=12.0f/57.295779513f;tick();motors[0].speed_rpm=BASIC_PRO_START_SPEED_DPS+1;tick();assert(basic_pro_state==3 && basic_pro_stop_reason==9);
 /* Dedicated support-to-upright startup: signed drive, ramp, guards and handoff. */
 for(int side=-1;side<=1;side+=2){
  setup();angle=(BASIC_PRO_NEUTRAL_DEG+side*14.0f)/57.295779513f;tick();
  assert(basic_pro_state==2 && basic_pro_start_phase==1 && last[0]==0 && last[1]==0);
  for(unsigned i=0;i<50;i++){tick();assert(fabsf(last[0])<=BASIC_PRO_START_TORQUE_LIMIT && last[0]*side<=0 && last[0]==-last[1]);}
  angle=BASIC_PRO_NEUTRAL_DEG/57.295779513f;gyro[1]=.8f*side;tick();
  assert(last[0]*side<0); /* PD damping is immediate, not limited by old command slew. */
  gyro[1]=0;for(unsigned i=0;i<12;i++)tick();assert(basic_pro_start_phase==2 && basic_pro_state==2);
  for(unsigned i=0;i<40;i++)tick();assert(basic_pro_control_ready);rc.rc.ch[1]=100;for(unsigned i=0;i<20;i++)tick();assert(basic_pro_diag[5]>0);
 }
 setup();angle=-15.0f/57.295779513f;rc.rc.ch[1]=100;tick();assert(!on[0] && basic_pro_state==1 && (basic_pro_wait_mask&64));
 rc.rc.ch[1]=0;tick();assert(basic_pro_start_phase==1);rc.rc.s[1]=1;tick();assert(basic_pro_state==0 && off[0] && off[1]);
 setup();angle=-25.0f/57.295779513f;tick();assert(!on[0] && basic_pro_state==1 && (basic_pro_wait_mask&128));
 setup();angle=-15.0f/57.295779513f;tick();for(unsigned i=0;i<160 && basic_pro_state==2;i++)tick();assert(basic_pro_state==3 && basic_pro_stop_reason==11 && basic_pro_start_phase==3);
 setup();angle=-15.0f/57.295779513f;tick();motors[0].speed_rpm=BASIC_PRO_FRONT_START_SPEED_DPS+1;tick();assert(basic_pro_state==3 && basic_pro_stop_reason==9);
 setup();angle=-15.0f/57.295779513f;tick();angle=-23.0f/57.295779513f;tick();assert(basic_pro_state==3 && basic_pro_stop_reason==7);
 setup();angle=-15.0f/57.295779513f;tick();online=false;tick();assert(basic_pro_state==3 && basic_pro_stop_reason==2);
 setup();angle=-15.0f/57.295779513f;tick();leg_ready=false;tick();assert(basic_pro_state==3 && basic_pro_stop_reason==3);
 setup();angle=-15.0f/57.295779513f;tick();fail_torque=1;tick();assert(basic_pro_state==3 && basic_pro_stop_reason==8);
 setup();angle=-15.0f/57.295779513f;tick();
 for(unsigned i=0;i<310 && basic_pro_state==2;i++){angle=(-15.0f+fminf(i*.03f,6.0f))/57.295779513f;tick();}
 assert(basic_pro_state==3 && basic_pro_stop_reason==11);
 puts("PASS: real basic pro 30s continuous run, original P/D signs, inverted-pendulum velocity feedback, proportional stick, bounded release slew, rate-aware anti-windup and bidirectional braking and bounded float integral, yaw/trim, lift below45deg, explicit reasons, fresh/calibration/leg/RC/TX guards, zero-before-enable, stop-to-rearm, overspeed and frozen stop evidence");
}
"""
src=(root/'application/CAN_receive.c').read_text(encoding='gbk')
a=src.index('void wheel_basic_status_poll(void)');b=src.index('{',a)+1;depth=1
while depth:depth+=(src[b]=='{')-(src[b]=='}');b+=1
actual=src[a:b]
mock='static bool wheel_test_send(uint16_t id,uint8_t *b){assert((id==0x141 || id==0x143) && b[0]==0x9A);for(unsigned i=1;i<8;i++)assert(b[i]==0);diagpolls++;return true;}\n'
code=code.replace('void wheel_basic_status_poll(void){diagpolls++;}',mock+actual)
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-std=c99','-Wall','-Wextra','-Werror','-I'+str(root/'application'),str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)

