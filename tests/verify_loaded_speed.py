"""Exercise real A2 loaded test state machine with its exact build options."""
from pathlib import Path
import runpy,subprocess,tempfile,argparse
parser=argparse.ArgumentParser();parser.add_argument("--pid-trial",action="store_true");parser.add_argument("--ki30",action="store_true");args=parser.parse_args()
root=Path(__file__).resolve().parents[1]
code=runpy.run_path(str(Path(__file__).with_name('verify_wheel_dual.py')))['code']
code=code[:code.index('int main(void)')]
if not args.pid_trial:
 code=code.replace('assert(actual[0][4]==250 && actual[1][4]==250)','assert(actual[0][4]==50 && actual[1][4]==50)')
code=code.replace('b[2]==64 && b[3]==0','b[2]==0 && b[3]==4')
code+=r'''
int main(void){
 assert(WHEEL_TEST_SPEED_CENTIDPS==9000 && WHEEL_TEST_DURATION_MS==1500 && WHEEL_TEST_IQ_LIMIT==1024);
 reset(0);start();assert(wheel_test_state==2 && enables[0]==1 && enables[1]==1);
 for(now=1020;now<2500;now+=20){wheel_feedback_tick[0]=wheel_feedback_tick[1]=now;wheel_dual_drive_tick();assert(wheel_test_state==2);}
 wheel_dual_drive_tick();assert(wheel_test_state==3 && wheel_test_reason==0 && wheel_test_exit_elapsed==1500);restored();
 assert(speeds[0]>50 && speeds[0]==speeds[1]);
 rc.rc.s[1]=1;wheel_dual_drive_tick();rc.rc.s[1]=3;wheel_dual_drive_tick();assert(enables[0]==1);
 for(unsigned i=0;i<2;i++){
  reset(0);start();uint8_t high[8]={0x9C,0,0,0,151,0,0,0};wheel_test_observe(i,high);wheel_dual_drive_tick();assert(wheel_test_reason==3);
  reset(0);start();now+=101;wheel_feedback_tick[1-i]=now;wheel_dual_drive_tick();assert(wheel_test_reason==2);
  reset(0);start();uint8_t travel[8]={0x9C,0,0,0,0,0,0x56,0x55};wheel_test_observe(i,travel);wheel_dual_drive_tick();assert(wheel_test_reason==6);
 }
 reset(0);leg_ready=false;start();assert(!enables[0]);
 reset(0);start();leg_ready=false;wheel_dual_drive_tick();assert(wheel_test_reason==8);
 reset(0);start();online=false;wheel_dual_drive_tick();assert(wheel_test_reason==1);
 reset(0);start();rc.rc.s[1]=1;wheel_dual_drive_tick();assert(wheel_test_reason==5);
 reset(0);start();now+=20;tx_ok=false;wheel_dual_drive_tick();assert(wheel_test_reason==4 && closes[0]>=2 && closes[1]>=2);
 puts("PASS: actual A2 90dps signed dual ramp, raw IQ limit1024 packing, PID preservation/restoration, 1500ms/one-shot/150dps/120deg/RC/feedback/leg/TX guards");
}
'''
if args.ki30:
 code=code.replace("actual[0][4]==250 && actual[1][4]==250", "actual[0][4]==50 && actual[1][4]==50 && actual[0][5]==30 && actual[1][5]==30")
if args.pid_trial:
 code=code.replace('wheel_test_reason==4 && closes[0]>=2', 'wheel_test_reason==10 && closes[0]>=2')
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 flags=['-DBASIC_PRO_MODE=0','-DDM_WHEEL_JOINT_TEST=1','-DWHEEL_BALANCE_BENCH=0','-DWHEEL_TORQUE_TEST=0','-DWHEEL_PID_TUNING_TEST='+str(int(args.pid_trial)),'-DWHEEL_TEST_SPEED_CENTIDPS=9000','-DWHEEL_TEST_IQ_LIMIT=1024','-DWHEEL_TEST_MAX_SPEED_DPS=150','-DWHEEL_TEST_DURATION_MS=1500']
 if args.ki30: flags+=['-DWHEEL_PID_TRIAL_KP=50','-DWHEEL_PID_TRIAL_KI=30']
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe',*flags,'-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-variable','-Wno-unused-function','-I'+str(root/'application'),str(p/'test.c'),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
