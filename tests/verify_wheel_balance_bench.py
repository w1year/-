"""Exercise actual IMU-limited A1 bench control with shared protocol mocks."""
from pathlib import Path
import runpy,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
code=runpy.run_path(str(Path(__file__).with_name('verify_wheel_torque.py')))['code']
code='#include <math.h>\n'+code[:code.index('int main(void)')]
code=code.replace('typedef struct {struct{',r'''static float imu_angles[3],imu_gyro[3];
volatile uint32_t INS_sample_tick,INS_sample_count;
extern volatile float wheel_bench_output;
const float *get_INS_angle_point(void){return imu_angles;}
const float *get_gyro_data_point(void){return imu_gyro;}
typedef struct {struct{''',1)
code=code.replace('  if(i)expected=-expected;', '  expected=(int32_t)wheel_bench_output; if(i)expected=-expected;')
code+=r'''
static void ready(void){
 reset(0);imu_angles[0]=imu_angles[1]=imu_angles[2]=0;imu_gyro[0]=imu_gyro[1]=imu_gyro[2]=0;
 INS_sample_count=1;INS_sample_tick=now;wheel_bench_waiting=0;
 start();assert(wheel_test_state==1 && wheel_bench_waiting && !enables[0] && !enables[1]);
 imu_angles[1]=-.02f;start();assert(wheel_test_state==2 && enables[0]==1 && enables[1]==1);
}
int main(void){
 reset(0);wheel_bench_waiting=0;imu_angles[1]=imu_angles[2]=imu_gyro[1]=0;INS_sample_count=1;INS_sample_tick=now;
 start();assert(wheel_test_state==1 && wheel_bench_waiting && !enables[0]);
 now+=10001;INS_sample_tick=now;wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;wheel_dual_drive_tick();
 assert(wheel_test_reason==11 && wheel_bench_fault==6 && !enables[0] && !enables[1]);
 ready();now+=120;INS_sample_tick=now;wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;
 imu_angles[1]=-.05f;wheel_dual_drive_tick();assert(wheel_bench_output>0);
 now+=20;INS_sample_tick=now;wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;
 imu_angles[1]=.05f;wheel_dual_drive_tick();assert(wheel_bench_output<0);
 float u;imu_angles[1]=0;imu_gyro[1]=.1f;assert(wheel_balance_compute(&u) && u<0);
 imu_gyro[1]=-.1f;assert(wheel_balance_compute(&u) && u>0);
 imu_angles[1]=-.13f;imu_gyro[1]=-2;assert(wheel_balance_compute(&u) && u==WHEEL_BENCH_MAX_RAW);
 imu_angles[1]=.13f;imu_gyro[1]=2;assert(wheel_balance_compute(&u) && u==-WHEEL_BENCH_MAX_RAW);
 ready();now+=51;wheel_dual_drive_tick();assert(wheel_test_reason==11 && wheel_bench_fault==2 && wheel_bench_fault_data[3]==51 && closes[0]==2 && closes[1]==2);
 ready();imu_angles[1]=.15f;wheel_dual_drive_tick();assert(wheel_test_reason==11 && wheel_bench_fault==4);
 ready();imu_angles[2]=.2f;wheel_dual_drive_tick();assert(wheel_test_reason==11 && wheel_bench_fault==5);
 ready();imu_gyro[1]=NAN;wheel_dual_drive_tick();assert(wheel_test_reason==11 && wheel_bench_fault==3);
 ready();imu_angles[1]=-.052359878f;for(now=1020;now<3000;now+=20){INS_sample_tick=now;wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;wheel_dual_drive_tick();assert(wheel_test_state==2);}
 wheel_dual_drive_tick();assert(wheel_test_reason==0 && wheel_test_exit_elapsed==2000 && wheel_bench_trace_count>80 && wheel_bench_fault==0 && wheel_bench_output>0);
 rc.rc.s[1]=1;wheel_dual_drive_tick();rc.rc.s[1]=3;wheel_dual_drive_tick();assert(enables[0]==1);
 if(DM_WHEEL_JOINT_TEST){
  ready();leg_ready=false;wheel_dual_drive_tick();assert(wheel_test_reason==8 && closes[0]==2 && closes[1]==2);
  reset(0);wheel_bench_waiting=0;imu_angles[1]=imu_angles[2]=imu_gyro[1]=0;INS_sample_tick=now;
  leg_ready=false;start();assert(!wheel_bench_waiting && !enables[0] && !enables[1]);
  leg_ready=true;start();assert(wheel_bench_waiting && !enables[0]);
  leg_ready=false;wheel_dual_drive_tick();assert(wheel_test_reason==8 && !enables[0] && !enables[1]);
 }
 ready();online=false;wheel_dual_drive_tick();assert(wheel_test_reason==1);
 ready();rc.rc.s[1]=1;wheel_dual_drive_tick();assert(wheel_test_reason==5);
 ready();uint8_t high[8]={0xA1,0,0,0,76,0,0,0};wheel_test_observe(1,high);wheel_dual_drive_tick();assert(wheel_test_reason==3);
 ready();now+=20;INS_sample_tick=now;tx_ok=false;wheel_dual_drive_tick();assert(wheel_test_reason==4 && closes[0]==2 && closes[1]==2);
 puts("PASS: actual IMU bench PD signs/axis, configured torque clamp, 50ms freshness, 8deg relative tilt/10deg roll/nonfinite exits, opposite A1 bytes, 2s and one-shot, trace and RC/speed/TX stops");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DWHEEL_DRIVE_TEST=1','-DWHEEL_BALANCE_BENCH=1','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=1','-DWHEEL_PID_TUNING_TEST=0','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-variable','-Wno-unused-function','-I'+str(root/'application'),str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
