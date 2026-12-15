"""Exercise signed leg-height IK with fixed branch, constant x and equal delta height."""
from pathlib import Path
import subprocess,tempfile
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
#include "leg_height_control.h"
int main(void){
 float base[4]={-.360156745f,-.311710238f,-.234651566f,-.321246535f};float actual[4],out[4],prev[4];
 for(unsigned i=0;i<4;i++)actual[i]=base[i];assert(leg_teach_prepare(base));
 float bl=leg_height_base[0],br=leg_height_base[1],bx0=leg_height_x[0],bx1=leg_height_x[1];
 for(unsigned n=0;n<1000;n++){
  for(unsigned i=0;i<4;i++)prev[i]=actual[i];assert(leg_teach_update(660,.01f,true,actual,out));
  for(unsigned i=0;i<4;i++){assert(fabsf(out[i]-prev[i])<=.00201f);actual[i]=out[i];}
  float x,h;assert(leg_signed_pose(out[0],out[1],&x,&h));assert(fabsf(x-bx0)<.1f);
  float dl=h-bl;assert(leg_signed_pose(out[3],out[2],&x,&h));assert(fabsf(x-bx1)<.1f && fabsf(dl-(h-br))<.1f);
 }
 assert(leg_teach_s==1);for(unsigned i=0;i<4;i++)assert(fabsf(out[i]-base[i])>.20f);
 for(unsigned n=0;n<200;n++){assert(leg_teach_update(0,.01f,true,actual,out));assert(leg_teach_s==1);}
 for(unsigned n=0;n<1000;n++){for(unsigned i=0;i<4;i++)prev[i]=actual[i];assert(leg_teach_update(-660,.01f,true,actual,out));for(unsigned i=0;i<4;i++){assert(fabsf(out[i]-prev[i])<=.00201f);actual[i]=out[i];}}
 assert(leg_teach_s==0);for(unsigned i=0;i<4;i++)assert(fabsf(out[i]-base[i])<.00001f);
 assert(leg_teach_prepare(base));leg_teach_s=.5f;float l,h;assert(leg_teach_targets(.5f,actual,&l,&h));float before=(l+h)*.5f;
 for(unsigned i=0;i<100;i++){assert(leg_teach_update(370,.01f,true,actual,out));for(unsigned j=0;j<4;j++)actual[j]=out[j];}
 assert((dm_leg_teach_diag[1]+dm_leg_teach_diag[2])*.5f-before>2.8f);
 float crossing[4]={-.443318635f,-.360157669f,-.431111455f,-.282718092f};assert(!leg_teach_prepare(crossing));
 base[0]=NAN;assert(!leg_teach_prepare(base));
 puts("PASS: four-joint signed IK, captured-start continuity, constant wheel x, equal L/R height offsets, branch/range checks, 0.2rad/s slew, 3mm/s half-stick, hold and bounded return");
}
"""
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code);exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-std=c99','-I'+str(root/'application'),str(p/'test.c'),'-lm','-o',str(exe)],check=True);subprocess.run([str(exe)],check=True)
