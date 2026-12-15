#include "bsp_buzzer.h"
#include "main.h"

extern TIM_HandleTypeDef htim4;
static uint8_t fault_active;
static uint8_t fault_tone;

void buzzer_on(uint16_t psc, uint16_t pwm)
{
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    if (!fault_active) {
        __HAL_TIM_PRESCALER(&htim4,psc);
        __HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_3,pwm);
    }
    __set_PRIMASK(irq);
}

void buzzer_off(void)
{
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    if (!fault_active) __HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_3,0U);
    __set_PRIMASK(irq);
}

void buzzer_fault_control(uint8_t active, uint8_t tone)
{
    if (active==fault_active && tone==fault_tone) return;
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    fault_active=active;
    fault_tone=tone;
    if (tone) __HAL_TIM_PRESCALER(&htim4,1U);
    __HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_3,tone ? 30000U : 0U);
    __set_PRIMASK(irq);
}
