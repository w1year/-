"""Exercise actual taught-path geometry and prove leg-only image never enables wheels."""
from pathlib import Path
import subprocess,tempfile,runpy
root=Path(__file__).resolve().parents[1]
code=r"""
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include "dm_config.h"
typedef struct {float minimum,maximum;} C;
static C dm_joint_config[4]={{-.5f,1.3f},{-.5f,1.3f},{-.5f,1.3f},{-.5f,1.3f}};
#include "leg_teach_control.h"
int main(void){
 float base[4]={-.443318635f,-.360157669f,-.431111455f,-.282718092f};
 float actual[4],out[4],before[4];for(unsigned i=0;i<4;i++)actual[i]=base[i];
 assert(leg_teach_prepare(base));assert(dm_leg_teach_diag[5]>94 && dm_leg_teach_diag[5]<97);
 for(unsigned i=0;i<100;i++)assert(leg_teach_update(660,.01f,false,actual,out));assert(leg_teach_s==0);
 float prev_h=dm_leg_teach_diag[1];
 for(unsigned n=0;n<1100;n++){
  for(unsigned i=0;i<4;i++)before[i]=actual[i];
  assert(leg_teach_update(660,.01f,true,actual,out));
  for(unsigned i=0;i<4;i++){assert(fabsf(out[i]-before[i])<=.002001f);actual[i]=out[i];}
  assert(dm_leg_teach_diag[1]>=prev_h-.001f);prev_h=dm_leg_teach_diag[1];
 }
 assert(leg_teach_s==1 && dm_leg_teach_diag[1]>111 && dm_leg_teach_diag[1]<115);
 for(unsigned i=0;i<200;i++)assert(leg_teach_update(0,.01f,true,actual,out));assert(leg_teach_s==1);
 for(unsigned n=0;n<1100;n++){assert(leg_teach_update(-660,.01f,true,actual,out));for(unsigned i=0;i<4;i++)actual[i]=out[i];}
 assert(leg_teach_s==0);for(unsigned i=0;i<4;i++)assert(fabsf(out[i]-base[i])<.00001f);
 assert(!leg_teach_update(0,1,true,actual,out));actual[0]=NAN;assert(!leg_teach_prepare(actual));
 for(unsigned i=0;i<4;i++)actual[i]=base[i]+leg_teach_taught_delta[i];assert(!leg_teach_prepare(actual));
 float current[4]={-.360538214f,-.124787107f,-.232362747f,-.318957716f};assert(leg_teach_prepare(current));
 leg_teach_s=.5f;float hl,hr;assert(leg_teach_targets(.5f,actual,&hl,&hr));float start_h=(hl+hr)*.5f;
 for(unsigned n=0;n<100;n++){assert(leg_teach_update(370,.01f,true,actual,out));for(unsigned i=0;i<4;i++)actual[i]=out[i];}
 float moved=(dm_leg_teach_diag[1]+dm_leg_teach_diag[2])*.5f-start_h;assert(moved>2.8f && moved<3.2f);

 puts("PASS: measured signed geometry, captured start, taught path bounds, monotonic extension, motor slew, deadband/hold, bounded return and invalid-pose rejection");
}
"""
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code);exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-std=c99','-I'+str(root/'application'),str(p/'test.c'),'-lm','-o',str(exe)],check=True);subprocess.run([str(exe)],check=True)
g=runpy.run_path(str(Path(__file__).with_name('verify_basic_pro.py')))
wheel=g['code'].split('int main(void){',1)[0]+r"""
int main(void){setup();for(unsigned n=0;n<3000;n++){rc.rc.s[1]=3;rc.rc.ch[0]=rc.rc.ch[1]=660;tick();}
 assert(on[0]==0 && on[1]==0 && writes[0]==0 && writes[1]==0 && off[0]>0 && off[1]>0);
 assert(basic_pro_state==0 && basic_pro_leg_stop_request==0);
 puts("PASS: actual leg-only chassis loop never sends wheel enable or torque, periodically disables both wheels");}
"""
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(wheel);exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DDM_LEG_TEACH_ONLY=1','-std=c99','-I'+str(root/'application'),str(p/'test.c'),'-lm','-o',str(exe)],check=True);subprocess.run([str(exe)],check=True)
