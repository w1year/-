"""Run the real balance and passive diagnostic functions with known body angles."""
from pathlib import Path
import runpy,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
code=runpy.run_path(str(Path(__file__).with_name('verify_balance_chain.py')))['code']
code=code[:code.index('int main(void)')]
code=code.replace('const float *carangle;', 'const float *carangle;const float *chassis_gyro_data,*chassis_INS_angle;')
s=(root/'application/chassis_task.c').read_text(encoding='gbk')
a=s.index('volatile float balance_shadow[7]');b=s.index('float velocity_P',a)
code+=s[a:b]+r'''
int main(void){
 float angle=-.1f,gyro[3]={0,-.2f,0},angles[3]={0,-.1f,0};
 chassis_move_t m={.carangle=&angle,.chassis_gyro_data=gyro,.chassis_INS_angle=angles};
 now=100;balance_shadow_tick_update(&m);
 assert(balance_shadow_valid && balance_shadow[4]>0 && balance_shadow[5]<0);
 assert(balance_shadow[3]==-.2f && balance_shadow_tick==100 && balance_shadow_count==1);
 angle=.1f;now+=10;balance_shadow_tick_update(&m);
 assert(balance_shadow[4]<0 && balance_shadow[5]>0 && balance_shadow[2]<0);
 angle=NAN;balance_shadow_tick_update(&m);
 assert(!balance_shadow_valid && balance_shadow[4]==0 && balance_shadow[5]==0);
 puts("PASS: actual passive balance targets forward on nose down, reverse on nose up, right sign inversion, tick/count, pitch gyro axis and invalid input zero; diagnostic function sends no motor commands");
}
'''
assert 'send_9025' not in s[a:b]
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-std=c99','-Wall','-Wextra','-Werror',str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
