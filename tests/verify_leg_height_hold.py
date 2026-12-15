"""Exercise the actual hold task wired to the new taught-path controller."""
from pathlib import Path
import runpy,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
g=runpy.run_path(str(Path(__file__).with_name('verify_migration.py')))
support=g['hold_support'].replace('assert(fabsf(q-DM_REFERENCE_JOINT_RAD)<2e-6f);position_calls++;return true;', 'assert(q>=dm_joint_config[i].minimum && q<=dm_joint_config[i].maximum);mock_motor[i]=dm_joint_config[i].zero+dm_joint_config[i].direction*q;position_calls++;return true;')
main=r"""
volatile uint8_t wheel_test_state,INS_calibration_state=2;
static const float leg_teach_reference[4]={-.360156745f,-.311710238f,-.234651566f,-.321246535f};
int main(void){
 leg_move.chassis_RC=&mock_rc;leg_move.chassis_INS_angle=mock_angles;
 for(unsigned i=0;i<4;i++)mock_motor[i]=dm_joint_config[i].zero+dm_joint_config[i].direction*leg_teach_reference[i];
 mock_rc.rc.s[1]=1;hold_test_tick();mock_rc.rc.s[1]=3;hold_test_tick();assert(dm_hold_state==2 && enable_calls==4);
 mock_rc.rc.ch[3]=660;
 for(mock_now=10;mock_now<12000;mock_now+=10){hold_test_tick();assert(dm_hold_state==2);}
 assert(leg_teach_s==1 && dm_leg_teach_diag[1]>110);mock_rc.rc.ch[3]=0;
 for(;mock_now<20000;mock_now+=10){hold_test_tick();assert(dm_hold_state==2 && leg_teach_s==1);}
 mock_rc.rc.ch[3]=-660;
 for(;mock_now<32000;mock_now+=10){hold_test_tick();assert(dm_hold_state==2);}
 assert(leg_teach_s==0);mock_rc.rc.s[1]=1;hold_test_tick();assert(!mock_enabled);
 mock_rc.rc.ch[3]=0;mock_rc.rc.s[1]=3;hold_test_tick();assert(dm_hold_state==2 && enable_calls==8);
 mock_online=false;hold_test_tick();assert(!mock_enabled && dm_hold_last_exit_reason==1);
 puts("PASS: actual leg task captures before enable, runs taught motion/hold/return without wheel bench timeout, stops on switch and remote loss, re-arms from baseline");
}
"""
code=g['preamble']+g['mi']+'\n'+g['types']+'\n'+g['macros']+'\n'+g['prototypes']+'\n#include "leg_height_control.h"\n'+g['source']+support+main
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'can.h').write_text('#include <stdint.h>\n#include <stdbool.h>\nuint32_t HAL_GetTick(void);\nstatic inline uint32_t __get_PRIMASK(void){return 0;}\nstatic inline void __disable_irq(void){}\nstatic inline void __set_PRIMASK(uint32_t x){(void)x;}\n')
 (p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DBASIC_PRO_MODE=1','-DDM_WHEEL_JOINT_TEST=1','-DDM_LEG_TEACH_ONLY=1','-std=c99','-I'+str(p),'-I'+str(root/'application'),str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
