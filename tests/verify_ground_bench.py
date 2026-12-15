"""Verify assisted ground candidate starts at leg readiness, with bounded outputs."""
from pathlib import Path
import runpy,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
code=runpy.run_path(str(Path(__file__).with_name('verify_wheel_balance_bench.py')))['code']
code=code[:code.index('static void ready(void)')]
code+=r'''
static void ready(void){
 reset(0);imu_angles[1]=imu_angles[2]=imu_gyro[1]=0;INS_sample_count=1;INS_sample_tick=now;wheel_bench_waiting=0;
 start();assert(wheel_test_state==2 && !wheel_bench_waiting && enables[0]==1 && enables[1]==1);
}
int main(void){
 reset(0);imu_angles[1]=.3f;imu_angles[2]=imu_gyro[1]=0;INS_sample_count=1;INS_sample_tick=now;
 start();assert(wheel_bench_fault==7 && !enables[0] && !enables[1]);
 ready();assert(wheel_bench_reference==0);
 now+=120;INS_sample_tick=now;wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;imu_angles[1]=-.05f;
 wheel_dual_drive_tick();assert(wheel_bench_output>0 && wheel_bench_reference==0);
 now+=20;INS_sample_tick=now;wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;imu_angles[1]=.05f;
 wheel_dual_drive_tick();assert(wheel_bench_output<0);
 ready();now=3000;INS_sample_tick=now;wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;wheel_dual_drive_tick();assert(wheel_test_reason==0 && wheel_test_exit_elapsed==2000);
 rc.rc.s[1]=1;wheel_dual_drive_tick();rc.rc.s[1]=3;wheel_dual_drive_tick();assert(enables[0]==1);
 ready();leg_ready=false;wheel_dual_drive_tick();assert(wheel_test_reason==8 && closes[0]==2 && closes[1]==2);
 ready();now+=51;wheel_dual_drive_tick();assert(wheel_test_reason==11 && wheel_bench_fault==2);
 ready();imu_angles[1]=.15f;wheel_dual_drive_tick();assert(wheel_bench_fault==4);
 ready();imu_angles[2]=.2f;wheel_dual_drive_tick();assert(wheel_bench_fault==5);
 ready();uint8_t high[8]={0xA1,0,0,0,(WHEEL_TEST_MAX_SPEED_DPS+1)&255,(WHEEL_TEST_MAX_SPEED_DPS+1)>>8,0,0};
 wheel_test_observe(0,high);wheel_dual_drive_tick();assert(wheel_test_reason==3);
 ready();uint8_t travel[8]={0xA1,0,0,0,0,0,(WHEEL_TEST_MAX_TRAVEL_COUNTS+1)&255,(WHEEL_TEST_MAX_TRAVEL_COUNTS+1)>>8};
 wheel_test_observe(1,travel);wheel_dual_drive_tick();assert(wheel_test_reason==6);
 ready();online=false;wheel_dual_drive_tick();assert(wheel_test_reason==1);
 ready();rc.rc.s[1]=1;wheel_dual_drive_tick();assert(wheel_test_reason==5);
 reset(0);INS_sample_tick=now;leg_ready=false;start();assert(!enables[0] && !enables[1]);
 puts("PASS: assisted candidate starts only with ready legs, zero staged before enable, captured reference held, opposite PD corrections, 2s exit and one-shot, leg/IMU/tilt/roll/RC failure stops");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DWHEEL_GROUND_BENCH=1','-DWHEEL_DRIVE_TEST=1','-DWHEEL_BALANCE_BENCH=1','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=1','-DWHEEL_PID_TUNING_TEST=0','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-variable','-Wno-unused-function','-I'+str(root/'application'),str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
