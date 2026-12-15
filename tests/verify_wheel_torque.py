"""Exercise actual A1 bench path using the shared dual test HAL mocks."""
from pathlib import Path
import runpy,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
code=runpy.run_path(str(Path(__file__).with_name('verify_wheel_dual.py')))['code']
code=code[:code.index('int main(void)')]
code=code.replace('assert(actual[0][4]==250 && actual[1][4]==250);','assert(actual[0][4]==50 && actual[1][4]==50);')
code=code.replace(' if(b[0]==0xA2){',r''' if(b[0]==0xA1){
  int16_t value=(int16_t)((uint16_t)b[4]|((uint16_t)b[5]<<8));
  uint32_t t=now-wheel_test_started;
  int32_t expected=t<WHEEL_TEST_RAMP_MS ? (int32_t)((int64_t)WHEEL_TEST_TORQUE_RAW*t/WHEEL_TEST_RAMP_MS) : WHEEL_TEST_TORQUE_RAW;
  if(i)expected=-expected;
  assert(value==expected && !b[1] && !b[2] && !b[3] && !b[6] && !b[7]);speeds[i]++;return true;
 }
 if(b[0]==0xA2){assert(0 && "A2 is forbidden in torque test");''')
code+=r'''
int main(void){
 reset(0);start();assert(wheel_test_state==2 && enables[0]==1 && enables[1]==1);
 for(now=1020;now<1000+WHEEL_TEST_DURATION_MS;now+=20){wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;wheel_dual_drive_tick();assert(wheel_test_state==2);}
 wheel_dual_drive_tick();assert(wheel_test_state==3 && wheel_test_reason==0 && wheel_test_exit_elapsed==WHEEL_TEST_DURATION_MS);restored();
 rc.rc.s[1]=1;wheel_dual_drive_tick();rc.rc.s[1]=3;wheel_dual_drive_tick();assert(enables[0]==1);
 for(unsigned i=0;i<2;i++){
  reset(0);start();uint8_t high[8]={0xA1,0,0,0,76,0,0,0};wheel_test_observe(i,high);wheel_dual_drive_tick();assert(wheel_test_reason==3);
  reset(0);start();uint8_t travel[8]={0xA1,0,0,0,0,0,0x56,0x15};wheel_test_observe(i,travel);wheel_dual_drive_tick();assert(wheel_test_reason==6);
  reset(0);start();now+=101;wheel_feedback_tick[1-i]=now;wheel_dual_drive_tick();assert(wheel_test_reason==2);
 }
 reset(0);start();online=false;wheel_dual_drive_tick();assert(wheel_test_reason==1);
 reset(0);start();rc.rc.s[1]=1;wheel_dual_drive_tick();assert(wheel_test_reason==5);
 reset(4);start();assert(wheel_test_reason==4 && closes[0]==2 && closes[1]==2);
 reset(0);start();now+=20;tx_ok=false;wheel_dual_drive_tick();assert(wheel_test_reason==4 && closes[0]==2 && closes[1]==2);
 puts("PASS: actual A1 signed opposite ramp to configured torque, zero before enable, no A2/PID changes, configured duration bound, A1 feedback speed/travel guards, RC/feedback/TX failure stops both and one-shot");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DDM_WHEEL_JOINT_TEST=0','-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=1','-DWHEEL_PID_TUNING_TEST=0','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-variable','-Wno-unused-function','-I'+str(root/'application'),str(p/'test.c'),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
