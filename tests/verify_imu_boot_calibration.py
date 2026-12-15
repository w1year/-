"""Exercise the real stationary boot calibration with fresh DMA event mocks."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1];s=(root/'application/INS_task.c').read_text(encoding='gbk')
a=s.rindex('volatile uint8_t INS_calibration_state;');src=s[a:]
code=r'''#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#define IMU_UPDATE_SHFITS 0
#define BMI088_GYRO_RX_BUF_DATA_OFFSET 0
#define BMI088_ACCEL_RX_BUF_DATA_OFFSET 0
static uint8_t gyro_dma_rx_buf[8],accel_dma_rx_buf[8],imu_read_flag,gyro_update_flag,accel_update_flag;
typedef struct {float gyro[3],accel[3],time;} D;
static D bmi088_real_data,bmi088_offset_data;
static uint32_t now,events,reads,mode;
uint32_t HAL_GetTick(void){return now;}
void osDelay(unsigned n){now+=n;events++;if(mode!=3){imu_read_flag=1;gyro_update_flag=1;if(mode!=4)accel_update_flag=1;}}
void BMI088_gyro_read_over(uint8_t*b,float*g){(void)b;reads++;g[0]=mode==2 ? .1f : ((mode==1 && events<500) ? (events%2 ? .1f : -.1f) : .006f);g[1]=-.003f;g[2]=.002f;}
void BMI088_accel_read_over(uint8_t*b,float*v,float*t){(void)b;v[0]=mode==5 ? NAN : .1f;v[1]=.2f;v[2]=mode==6 ? 0 : 9.8f;*t=0;}
'''+src+r'''
static void reset(unsigned m){mode=m;now=events=reads=0;imu_read_flag=gyro_update_flag=accel_update_flag=0;bmi088_offset_data.gyro[0]=123;}
int main(void){
 reset(0);mpu_offset_clc();assert(INS_calibration_state==2 && INS_calibration_samples==3000 && reads==3000 && events==3000);
 assert(fabsf(bmi088_offset_data.gyro[0]-.006f)<1e-6f && !gyro_update_flag && !accel_update_flag);
 reset(1);mpu_offset_clc();assert(INS_calibration_state==2 && INS_calibration_restarts>0 && now>=3498 && fabsf(bmi088_offset_data.gyro[0]-.006f)<1e-6f);
 for(unsigned m=2;m<=6;m++){reset(m);mpu_offset_clc();assert(INS_calibration_state==3 && now==30000 && bmi088_offset_data.gyro[0]==123);}
 reset(0);now=0xffffff00U;mpu_offset_clc();assert(INS_calibration_state==2 && events==3000);
 puts("PASS: actual fresh gyro/accel samples, full 3000 stationary samples, motion restarts, excessive mean/no DMA/missing accel/nonfinite/abnormal gravity rejected, 30s bounded failure and tick rollover");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-std=c99','-Wall','-Wextra','-Werror',str(p/'test.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
