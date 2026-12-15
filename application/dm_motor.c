#include "dm_motor.h"
#include "dm_startup_bounds.h"
#include "cmsis_os.h"
#include <math.h>
#include <string.h>

const dm_joint_config_t dm_joint_config[4] = DM_JOINT_CONFIG_INITIALIZER;
static dm_startup_bounds_t startup_bounds;
bool dm_capture_startup_bounds(const float q[4]){return dm_startup_bounds_capture(&startup_bounds,dm_joint_config,q);}
float dm_joint_command_min(unsigned i){return i<4U ? dm_startup_bounds_command_min(&startup_bounds,dm_joint_config,i) : 0;}
float dm_joint_feedback_min(unsigned i){return i<4U ? fmaxf(DM_START_CAPTURE_MIN_RAD,dm_joint_command_min(i)-DM_START_FEEDBACK_MARGIN_RAD) : 0;}
static volatile dm_feedback_t feedback[4];
volatile uint32_t dm_tx_errors;

/* Both active task senders must retain ownership until completion is checked. */
volatile uint8_t can1_tx_owner; /* 0 free, 1 DM task, 2 wheel task */
volatile uint32_t can1_tx_contention_count,can1_tx_lock_timeouts,can1_tx_max_wait_ms;
volatile uint8_t can1_tx_wait_mask,can1_tx_next_owner;
volatile uint32_t can1_tx_handoff_count;
bool can1_tx_acquire(uint8_t owner)
{
    uint32_t started=HAL_GetTick();
    bool waited=false;
    if(owner<1U || owner>2U)return false;
    uint8_t bit=(uint8_t)(1U<<(owner-1U));
    do{
        uint32_t irq=__get_PRIMASK();__disable_irq();
        can1_tx_wait_mask|=bit;
        bool turn=can1_tx_next_owner==0U || can1_tx_next_owner==owner ||
                  !(can1_tx_wait_mask & (1U<<(can1_tx_next_owner-1U)));
        bool available=can1_tx_owner==0U && turn;
        uint32_t elapsed=HAL_GetTick()-started;
        if(elapsed>can1_tx_max_wait_ms)can1_tx_max_wait_ms=elapsed;
        if(available){
            can1_tx_owner=owner;can1_tx_wait_mask&=(uint8_t)~bit;can1_tx_next_owner=0;
            __set_PRIMASK(irq);return true;
        }
        if(!waited){++can1_tx_contention_count;waited=true;}
        if(elapsed>=DM_TX_TIMEOUT_MS){
            can1_tx_wait_mask&=(uint8_t)~bit;
            if(can1_tx_next_owner==owner)can1_tx_next_owner=0;
            ++can1_tx_lock_timeouts;
            __set_PRIMASK(irq);return false;
        }
        __set_PRIMASK(irq);
        osDelay(1);
    }while(true);
}
void can1_tx_release(uint8_t owner)
{
    uint32_t irq=__get_PRIMASK();__disable_irq();
    if(can1_tx_owner==owner && owner>=1U && owner<=2U){
        uint8_t other=(uint8_t)(3U-owner);
        can1_tx_owner=0;
        if(can1_tx_wait_mask & (1U<<(other-1U))){
            can1_tx_next_owner=other;++can1_tx_handoff_count;
        }else can1_tx_next_owner=0;
    }
    __set_PRIMASK(irq);
}

/* Independent diagnostic ring for leg polling; no motor command changes. */
typedef struct {
    uint32_t tick,esr,tsr,elapsed;
    uint16_t id;
    uint8_t opcode,mode,cause,special;
    uint16_t mailbox;
    uint8_t data[8];
} dm_tx_error_t;
volatile dm_tx_error_t dm_tx_error_records[16];
volatile uint32_t dm_tx_error_head;
static void dm_tx_error_record(uint16_t id,const uint8_t data[8],uint8_t cause,uint32_t mailbox,uint32_t started)
{
    uint32_t n=dm_tx_error_head;
    dm_tx_error_records[n].tick=HAL_GetTick();
    dm_tx_error_records[n].esr=hcan1.Instance->ESR;
    dm_tx_error_records[n].tsr=hcan1.Instance->TSR;
    dm_tx_error_records[n].elapsed=HAL_GetTick()-started;
    dm_tx_error_records[n].id=id;
    dm_tx_error_records[n].opcode=data[0];
    dm_tx_error_records[n].mode=DM_FEEDBACK_ONLY;
    dm_tx_error_records[n].cause=cause;
    dm_tx_error_records[n].special=data[7]; /* FC enable, FD disable/poll, FE zero */
    dm_tx_error_records[n].mailbox=(uint16_t)mailbox;
    for(unsigned j=0;j<8U;++j)dm_tx_error_records[n].data[j]=data[j];
    dm_tx_error_head=(n+1U)%16U;
    ++dm_tx_errors;
}

static bool send_frame_locked(uint16_t id, uint8_t data[8])
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox, started = HAL_GetTick();
    header.StdId = id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8;
    do {
        uint32_t irq = __get_PRIMASK();
        HAL_StatusTypeDef result = HAL_BUSY;
        __disable_irq();
        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 0U)
            result = HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox);
        __set_PRIMASK(irq);
        if (result == HAL_OK) {
            uint32_t tx_started = HAL_GetTick();
            while (HAL_CAN_IsTxMessagePending(&hcan1, mailbox)) {
                if ((uint32_t)(HAL_GetTick() - tx_started) >= DM_TX_TIMEOUT_MS) {
                    dm_tx_error_record(id,data,1,mailbox,started);
                    HAL_CAN_AbortTxRequest(&hcan1, mailbox);
                    return false;
                }
                osDelay(1);
            }
            uint32_t flag = mailbox == CAN_TX_MAILBOX0 ? CAN_FLAG_TXOK0 :
                (mailbox == CAN_TX_MAILBOX1 ? CAN_FLAG_TXOK1 : CAN_FLAG_TXOK2);
            if (__HAL_CAN_GET_FLAG(&hcan1, flag)) return true;
            dm_tx_error_record(id,data,2,mailbox,started);
            return false;
        }
        if (result == HAL_ERROR) break;
        osDelay(1);
    } while ((uint32_t)(HAL_GetTick() - started) < DM_TX_TIMEOUT_MS);
    dm_tx_error_record(id,data,3,0,started);
    return false;
}

static bool send_frame(uint16_t id,uint8_t data[8])
{
    uint32_t started=HAL_GetTick();
    if(!can1_tx_acquire(1)){dm_tx_error_record(id,data,4,0,started);return false;}
    bool result=send_frame_locked(id,data);
    can1_tx_release(1);
    return result;
}

bool dm_feedback_read(unsigned i, dm_feedback_t *out)
{
    uint32_t irq;
    if (i >= 4U || out == NULL) return false;
    irq = __get_PRIMASK();
    __disable_irq();
    *out = feedback[i];
    __set_PRIMASK(irq);
    return out->received != 0U;
}

bool dm_receive(uint16_t id, const uint8_t data[8])
{
    unsigned i;
    /* This driver does not issue parameter transactions. Ignore their replies. */
    if (data[1] == 0U && (data[2] == 0x33U || data[2] == 0x55U || data[2] == 0xAAU))
        return false;
    for (i = 0; i < 4U; ++i) {
        const dm_joint_config_t *cfg = &dm_joint_config[i];
        uint16_t p, v, t;
        dm_feedback_t value;
        /* Ordinary feedback only. Parameter replies are not state frames. */
        if (id != cfg->feedback_id || (data[0] & 15U) != cfg->id)
            continue;
        if (((data[0] >> 4) > 1U && (data[0] >> 4) < 8U) || (data[0] >> 4) > 14U)
            return false;
        p = ((uint16_t)data[1] << 8) | data[2];
        v = ((uint16_t)data[3] << 4) | (data[4] >> 4);
        t = ((uint16_t)(data[4] & 15U) << 8) | data[5];
        value.position = (2.0f * p / 65535.0f - 1.0f) * cfg->pmax;
        value.velocity = (2.0f * v / 4095.0f - 1.0f) * cfg->vmax;
        value.torque = (2.0f * t / 4095.0f - 1.0f) * cfg->tmax;
        value.state = data[0] >> 4;
        value.mos_temperature = data[6];
        value.rotor_temperature = data[7];
        value.timestamp = HAL_GetTick();
        value.received = 1;
        feedback[i] = value;
        return true;
    }
    return false;
}

float dm_joint_position(unsigned i, float motor_position)
{
    return dm_joint_config[i].direction *
           (motor_position - dm_joint_config[i].zero);
}

static bool dm_send_position(unsigned i, float joint_position, bool manual_height)
{
    uint8_t data[8];
    float position;
    const dm_joint_config_t *cfg;
    if (DM_FEEDBACK_ONLY || i >= 4U || !isfinite(joint_position)) return false;
    cfg = &dm_joint_config[i];
    if (joint_position < dm_joint_command_min(i) || joint_position > cfg->maximum)
        return false;
    position = cfg->zero + cfg->direction * joint_position;
    if (!isfinite(position) || fabsf(position) > cfg->pmax) return false;
    memcpy(data, &position, 4);
    float speed=manual_height ? cfg->vmax : DM_SPEED_LIMIT_RAD_S;
    memcpy(data + 4, &speed, 4);
    return send_frame(0x100U + cfg->id, data);
}

bool dm_position(unsigned i, float joint_position)
{
    return dm_send_position(i,joint_position,false);
}

bool dm_position_for_height(unsigned i, float joint_position)
{
    return dm_send_position(i,joint_position,true);
}

bool dm_special(unsigned i, uint8_t command)
{
    uint8_t data[8] = {255,255,255,255,255,255,255,0};
    if (i >= 4U || (DM_FEEDBACK_ONLY && command != 0xFDU)) return false;
    if (DM_HOLD_TEST && command != 0xFCU && command != 0xFDU) return false;
    data[7] = command;
    return send_frame(0x100U + dm_joint_config[i].id, data);
}

bool dm_feedback_ready(bool require_enabled)
{
    unsigned i;
    for (i = 0; i < 4U; ++i) {
        dm_feedback_t value;
        if (!dm_feedback_read(i, &value) ||
            (uint32_t)(HAL_GetTick() - value.timestamp) > DM_FEEDBACK_TIMEOUT_MS ||
            value.state > 1U || (require_enabled && value.state != 1U))
            return false;
    }
    return true;
}
