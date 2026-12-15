"""Exercise actual shared CAN1 ownership with simulated task contention."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1];s=(root/'application/dm_motor.c').read_text();a=s.index('/* Both active task senders');b=s.index('/* Independent diagnostic ring',a)
code=r'''#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <stdio.h>
#define DM_TX_TIMEOUT_MS 5U
static uint32_t now,mask,release_at;static unsigned delays;static uint8_t serve_waiter;
bool can1_tx_acquire(uint8_t owner);
void can1_tx_release(uint8_t owner);
uint32_t HAL_GetTick(void){return now;}
uint32_t __get_PRIMASK(void){return mask;}void __disable_irq(void){mask=1;}void __set_PRIMASK(uint32_t v){mask=v;}
void osDelay(unsigned ms){assert(mask==0);now+=ms;delays++;if(serve_waiter){uint8_t owner=serve_waiter;serve_waiter=0;assert(can1_tx_acquire(owner));can1_tx_release(owner);}if(release_at && now>=release_at){release_at=0;can1_tx_release(1);}}
'''+s[a:b]+r'''
int main(void){
 assert(!can1_tx_acquire(0) && can1_tx_owner==0);
 assert(can1_tx_acquire(1) && can1_tx_owner==1 && !delays);
 can1_tx_release(2);assert(can1_tx_owner==1);
 release_at=2;assert(can1_tx_acquire(2) && now==2 && can1_tx_owner==2);
 assert(can1_tx_contention_count==1 && !can1_tx_lock_timeouts && can1_tx_max_wait_ms==2);
 can1_tx_release(2);assert(!can1_tx_owner);
 assert(can1_tx_acquire(1));uint32_t before=now;
 assert(!can1_tx_acquire(2) && now-before==5 && can1_tx_owner==1);
 assert(can1_tx_lock_timeouts==1 && can1_tx_max_wait_ms==5);
 can1_tx_release(1);assert(can1_tx_acquire(2));can1_tx_release(2);
 now=0xfffffffdU;assert(can1_tx_acquire(1));before=now;
 assert(!can1_tx_acquire(2) && (uint32_t)(now-before)==5);can1_tx_release(1);
 mask=1;assert(can1_tx_acquire(1) && mask==1);can1_tx_release(1);assert(mask==1 && !can1_tx_owner);
 mask=0;assert(!can1_tx_acquire(3));
 for(uint8_t owner=1;owner<=2;owner++){
  uint8_t other=3-owner;assert(can1_tx_acquire(owner));
  can1_tx_wait_mask|=1U<<(other-1);can1_tx_release(owner);
  assert(can1_tx_next_owner==other && !can1_tx_owner);
  serve_waiter=other;before=now;assert(can1_tx_acquire(owner));
  assert(now-before==1 && can1_tx_wait_mask==0 && serve_waiter==0);
  can1_tx_release(owner);
 }
 assert(!can1_tx_owner && !can1_tx_wait_mask && !can1_tx_next_owner && can1_tx_handoff_count>=3);
 puts("PASS: fair handoff in both directions, no immediate reacquisition ahead of waiting peer; real shared ownership prevents competing task acquisition, wait/release, wrong-owner release rejection, 5ms wait timeout, recovery, tick wrap and interrupt-mask preservation");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-std=c99','-Wall','-Wextra','-Werror',str(p/'test.c'),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
