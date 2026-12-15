"""Check actual loaded fixed A1 pulse, independent from IMU angle error."""
from pathlib import Path
import runpy,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
code=runpy.run_path(str(Path(__file__).with_name('verify_wheel_torque.py')))['code']
code=code[:code.index('int main(void)')]
code+=r'''
int main(void){
 reset(0);start();assert(wheel_test_state==2 && enables[0]==1 && enables[1]==1);
 for(now=1020;now<1300;now+=20){wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;wheel_dual_drive_tick();assert(wheel_test_state==2);}
 wheel_dual_drive_tick();assert(wheel_test_reason==0 && wheel_test_exit_elapsed==300 && speeds[0]>10 && speeds[0]==speeds[1]);
 rc.rc.s[1]=1;wheel_dual_drive_tick();rc.rc.s[1]=3;wheel_dual_drive_tick();assert(enables[0]==1);
 reset(0);leg_ready=false;start();assert(!enables[0] && !enables[1]);
 reset(0);start();leg_ready=false;wheel_dual_drive_tick();assert(wheel_test_reason==8);
 for(unsigned i=0;i<2;i++){
  reset(0);start();uint8_t high[8]={0xA1,0,0,0,151,0,0,0};wheel_test_observe(i,high);wheel_dual_drive_tick();assert(wheel_test_reason==3);
  reset(0);start();uint8_t travel[8]={0xA1,0,0,0,0,0,0x56,0x15};wheel_test_observe(i,travel);wheel_dual_drive_tick();assert(wheel_test_reason==6);
  reset(0);start();now+=101;wheel_feedback_tick[1-i]=now;wheel_dual_drive_tick();assert(wheel_test_reason==2);
 }
 reset(0);start();online=false;wheel_dual_drive_tick();assert(wheel_test_reason==1);
 reset(0);start();rc.rc.s[1]=1;wheel_dual_drive_tick();assert(wheel_test_reason==5);
 reset(0);start();now+=20;tx_ok=false;wheel_dual_drive_tick();assert(wheel_test_reason==4 && closes[0]==2 && closes[1]==2);
 puts("PASS: actual loaded configured A1 ramp, zero-before-enable, 300ms exit, one shot, joint readiness/loss, 150dps/travel/feedback/RC/TX stops, no attitude-error dependency");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DWHEEL_LOAD_TORQUE_TEST=1','-DDM_WHEEL_JOINT_TEST=1','-DWHEEL_BALANCE_BENCH=0','-DWHEEL_TORQUE_TEST=1','-DWHEEL_PID_TUNING_TEST=0','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-variable','-Wno-unused-function','-I'+str(root/'application'),str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
