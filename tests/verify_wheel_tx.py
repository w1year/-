"""Test real bounded CAN sender and error metadata without hardware."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1];s=(root/'application/CAN_receive.c').read_text(encoding='gbk')
config=(root/'Src/can.c').read_text(encoding='gbk')
assert 'hcan1.Init.AutoRetransmission = ENABLE;' in config
assert 'hcan2.Init.AutoRetransmission = DISABLE;' in config
a=s.index('/* Error records remain writable');b=s.index('volatile uint8_t wheel_test_state,',a)
code=r'''#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <stdio.h>
#define DM_TX_TIMEOUT_MS 5
#define CAN_ID_STD 0
#define CAN_RTR_DATA 0
#define CAN_TX_MAILBOX0 1
#define CAN_TX_MAILBOX1 2
#define CAN_FLAG_TXOK0 10
#define CAN_FLAG_TXOK1 11
#define CAN_FLAG_TXOK2 12
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY} HAL_StatusTypeDef;
typedef struct {uint32_t StdId,IDE,RTR,DLC;} CAN_TxHeaderTypeDef;
typedef struct {uint32_t ESR,TSR;} Reg;
static Reg regs={0x123,0x456};static struct {Reg *Instance;} hcan1={&regs};
volatile uint8_t wheel_test_state;volatile uint32_t wheel_test_started;
static bool locked,lock_ok=true;static unsigned acquire_calls,release_calls;
bool can1_tx_acquire(uint8_t owner){assert(owner==2 && !locked);acquire_calls++;if(!lock_ok)return false;locked=true;return true;}
void can1_tx_release(uint8_t owner){assert(owner==2 && locked);locked=false;release_calls++;}
static uint32_t now,mode,aborts,traces;volatile uint32_t wheel_monitor_tx_errors;
uint32_t HAL_GetTick(void){return now;}
void osDelay(unsigned v){now+=v;}
uint32_t __get_PRIMASK(void){return 0;}void __disable_irq(void){}void __set_PRIMASK(uint32_t v){(void)v;}
#define HAL_CAN_GetTxMailboxesFreeLevel(h) (mode==3 ? 0U : 1U)
#define HAL_CAN_IsTxMessagePending(h,m) (mode==1)
#define HAL_CAN_AbortTxRequest(h,m) (++aborts)
#define __HAL_CAN_GET_FLAG(h,f) (mode!=2)
static HAL_StatusTypeDef HAL_CAN_AddTxMessage(void*h,CAN_TxHeaderTypeDef*head,uint8_t*d,uint32_t*m){(void)h;(void)head;(void)d;*m=1;return mode==4 ? HAL_ERROR : HAL_OK;}
static void wheel_trace_record(unsigned dir,uint16_t id,unsigned len,uint8_t*d){(void)dir;(void)id;(void)len;(void)d;traces++;}
'''+s[a:b]+r'''
int main(void){
 uint8_t bytes[8]={0xA2,0,64,0,1,2,3,4};now=1000;wheel_test_started=900;wheel_test_state=2;wheel_tx_phase=3;
 assert(wheel_test_send(0x143,bytes) && !wheel_monitor_tx_errors && traces==1);
 for(mode=1;mode<=4;mode++){
  uint32_t t=now;assert(!wheel_test_send(0x143,bytes));
  wheel_tx_error_t r=wheel_tx_error_records[mode-1];
  assert(r.id==0x143 && r.opcode==0xA2 && r.phase==3 && r.state==2 && r.esr==0x123 && r.tsr==0x456);
  assert(r.mailbox==(mode<=2 ? 1 : 0));
  assert(r.cause==(mode<=2 ? mode : 3) && r.tick==now && r.elapsed==now-900 && r.data[7]==4);
  assert(now-t<=6 && wheel_monitor_tx_errors==mode);
 }
 assert(aborts==1 && !locked && acquire_calls==release_calls);
 wheel_tx_phase=6;mode=2;
 for(unsigned i=0;i<20;i++)assert(!wheel_test_send(0x141,bytes));
 assert(wheel_monitor_tx_errors==24 && wheel_tx_error_head==8 && wheel_tx_error_records[7].phase==6);
 lock_ok=false;uint32_t released=release_calls;assert(!wheel_test_send(0x141,bytes));
 assert(wheel_tx_error_records[8].cause==4 && wheel_tx_error_records[8].mailbox==0 && release_calls==released && !locked);
 puts("PASS: real TXOK sender, pending timeout abort, missing TXOK, queue busy/error, bounded waits, error ID/opcode/time/phase/registers, ring wrap and post-stop errors");
}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'test.c').write_text(code,encoding='utf-8');exe=p/'test.exe'
 subprocess.run(['D:/Dev-Cpp/MinGW64/bin/gcc.exe','-DWHEEL_BALANCE_BENCH=0','-DBALANCE_SHADOW_TEST=0','-DWHEEL_TORQUE_TEST=0','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-variable',str(p/'test.c'),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
