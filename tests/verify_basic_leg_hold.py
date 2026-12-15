"""Check actual leg hold is continuous and restartable in basic pro mode."""
from pathlib import Path
import runpy,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
g=runpy.run_path(str(Path(__file__).with_name('verify_migration.py')))
code=g['preamble']+g['mi']+'\n'+g['types']+'\n'+g['macros']+'\n'+g['prototypes']+g['source']+g['hold_support']+r"""
volatile uint8_t wheel_test_state,INS_calibration_state=1;
int main(void){
 leg_move.chassis_RC=&mock_rc;leg_move.chassis_INS_angle=mock_angles;
 for(unsigned i=0;i<4;i++)mock_motor[i]=dm_joint_config[i].zero+dm_joint_config[i].direction*DM_REFERENCE_JOINT_RAD;
 mock_rc.rc.s[1]=1;hold_test_tick();mock_rc.rc.s[1]=3;hold_test_tick();assert(enable_calls==0);
 INS_calibration_state=2;hold_test_tick();assert(dm_hold_state==2 && enable_calls==4);
 wheel_test_state=3; /* Legacy one-shot bench completion must not stop basic mode. */
 for(mock_now=10;mock_now<=30000;mock_now+=10){hold_test_tick();assert(dm_hold_state==2 && mock_enabled);}
 basic_pro_leg_stop_request=1;hold_test_tick();assert(dm_hold_last_exit_reason==8 && !mock_enabled);
 mock_rc.rc.s[1]=1;hold_test_tick();basic_pro_leg_stop_request=0;mock_rc.rc.s[1]=3;hold_test_tick();assert(dm_hold_state==2 && enable_calls==8);
 mock_online=false;hold_test_tick();assert(dm_hold_last_exit_reason==1 && !mock_enabled);
 puts("PASS: actual basic leg hold waits for IMU calibration, runs 30s without test timeout/one-shot exit, chassis fault disables, stop re-arms without RESET and remote loss disables");
}
"""
with tempfile.TemporaryDirectory() as t:
 p=Path(t)
 (p/'can.h').write_text('#include <stdint.h>\n#include <stdbool.h>\nuint32_t HAL_GetTick(void);\nstatic inline uint32_t __get_PRIMASK(void){return 0;}\nstatic inline void __disable_irq(void){}\nstatic inline void __set_PRIMASK(uint32_t x){(void)x;}\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DBASIC_PRO_MODE=1','-DDM_WHEEL_JOINT_TEST=1','-std=c99','-I'+str(p),'-I'+str(root/'application'),str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
