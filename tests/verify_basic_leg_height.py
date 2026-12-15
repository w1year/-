"""Actual leg-task integration: preserve balance datum and gate height to stationary balance."""
from pathlib import Path
import runpy,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
g=runpy.run_path(str(Path(__file__).with_name('verify_migration.py')))
support=g['hold_support'].replace('assert(fabsf(q-DM_REFERENCE_JOINT_RAD)<2e-6f);position_calls++;return true;', 'assert(q>=dm_joint_config[i].minimum && q<=dm_joint_config[i].maximum);mock_motor[i]=dm_joint_config[i].zero+dm_joint_config[i].direction*q;position_calls++;return true;')
main=r"""
volatile uint8_t wheel_test_state,INS_calibration_state=2,basic_pro_state;
volatile uint32_t basic_pro_start_phase,basic_pro_control_ready=1;
volatile float basic_pro_diag[16];
int main(void){
 const float ref[4]={-.360156745f,-.359013259f,-.251818448f,-.320865065f};
 leg_move.chassis_RC=&mock_rc;leg_move.chassis_INS_angle=mock_angles;
 for(unsigned i=0;i<4;i++)mock_motor[i]=dm_joint_config[i].zero+dm_joint_config[i].direction*ref[i];
 mock_rc.rc.s[1]=1;hold_test_tick();float old_angle=leg_move.car_angle;
 mock_rc.rc.s[1]=3;hold_test_tick();assert(dm_hold_state==2 && leg_balance_geometry_ready);
 assert(fabsf(leg_move.car_angle-old_angle)<.00001f && leg_height_range==DM_LEG_MAX_DELTA_MM);
 mock_rc.rc.ch[3]=660;
 for(mock_now=10;mock_now<1000;mock_now+=10){hold_test_tick();assert(leg_teach_s==0 && dm_hold_state==2);}
 basic_pro_state=2;basic_pro_start_phase=1;
 for(;mock_now<2000;mock_now+=10){hold_test_tick();assert(leg_teach_s==0);}
 basic_pro_start_phase=2;
 for(;mock_now<10000;mock_now+=10){hold_test_tick();assert(dm_hold_state==2);}
 assert(leg_teach_s==1 && fabsf(dm_leg_teach_diag[1]-dm_leg_teach_diag[5]-DM_LEG_MAX_DELTA_MM)<.1f);
 assert(fabsf(leg_move.car_angle-old_angle)<.002f);
 mock_rc.rc.ch[3]=-660;mock_rc.rc.ch[1]=100;
 for(;mock_now<11000;mock_now+=10){hold_test_tick();assert(leg_teach_s==1);}
 mock_rc.rc.ch[1]=0;
 for(;mock_now<12000;mock_now+=10)hold_test_tick();assert(leg_teach_s<1 && leg_teach_s>0);
 float frozen=leg_teach_s;mock_rc.rc.ch[0]=100;
 for(;mock_now<13000;mock_now+=10){hold_test_tick();assert(leg_teach_s==frozen);}
 mock_rc.rc.ch[0]=0;basic_pro_diag[4]=50;
 for(;mock_now<14000;mock_now+=10){hold_test_tick();assert(leg_teach_s==frozen);}
 basic_pro_leg_stop_request=1;hold_test_tick();assert(!mock_enabled && dm_hold_last_exit_reason==8 && !leg_balance_geometry_ready);
 puts("PASS: actual integrated leg task preserves captured balance angular datum, uses signed geometry, waits for completed startup and stationary centered controls, bounds configured height range, freezes during driving/turning/speed and stops on chassis fault");
}
"""
code=g['preamble']+g['mi']+'\n'+g['types']+'\n'+g['macros']+'\n'+g['prototypes']+'\n#include "leg_height_control.h"\n'+g['source']+support+main
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'can.h').write_text('#include <stdint.h>\n#include <stdbool.h>\nuint32_t HAL_GetTick(void);\nstatic inline uint32_t __get_PRIMASK(void){return 0;}\nstatic inline void __disable_irq(void){}\nstatic inline void __set_PRIMASK(uint32_t x){(void)x;}\n')
 (p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DBASIC_PRO_MODE=1','-DDM_WHEEL_JOINT_TEST=1','-DBASIC_LEG_HEIGHT_CONTROL=1','-std=c99','-I'+str(p),'-I'+str(root/'application'),str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
