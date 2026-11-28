/********************************** (C) COPYRIGHT *******************************
 * File Name          : fan_pwm.c
 * Description        : TIM2 四路 25kHz 风扇 PWM（负占空比）
 *******************************************************************************/
#include "fan_pwm.h"

static uint16_t s_arr = 0;
static uint8_t s_duty[FAN_CH_NUM] = {0};

void fan_pwm_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure = {0};
    TIM_OCInitTypeDef TIM_OCInitStructure = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /*
     * 默认映射: TIM2 CH1~CH4 = PA0~PA3。
     * 此前可为 IN_FLOATING（高阻，供积木分压）；此处改为 AF_PP 后脚被推挽驱动。
     */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 48MHz / 25kHz = 1920，分辨约 0.05% */
    s_arr = (uint16_t)(SystemCoreClock / FAN_PWM_HZ);
    if (s_arr < 2u) {
        s_arr = 2u;
    }

    TIM_TimeBaseInitStructure.TIM_Period = s_arr - 1u;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);

    /*
     * 负占空比：PWM1 + 低有效极性
     * Pulse = duty% → 引脚低电平占比 = duty%，越大转速越高
     */
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_Low;
    TIM_OCInitStructure.TIM_OCNPolarity = TIM_OCNPolarity_High;
    TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Set;
    TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;

    TIM_OC1Init(TIM2, &TIM_OCInitStructure);
    TIM_OC2Init(TIM2, &TIM_OCInitStructure);
    TIM_OC3Init(TIM2, &TIM_OCInitStructure);
    TIM_OC4Init(TIM2, &TIM_OCInitStructure);

    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM2, ENABLE);

    TIM_CtrlPWMOutputs(TIM2, ENABLE);
    TIM_Cmd(TIM2, ENABLE);

    fan_pwm_set_duty(0, 0);
    fan_pwm_set_duty(1, 0);
    fan_pwm_set_duty(2, 0);
    fan_pwm_set_duty(3, 0);
}

void fan_pwm_set_duty(uint8_t ch, uint8_t duty)
{
    uint16_t pulse;

    if (ch >= FAN_CH_NUM) {
        return;
    }
    if (duty > 100u) {
        duty = 100u;
    }

    s_duty[ch] = duty;
    pulse = (uint16_t)(((uint32_t)duty * s_arr) / 100u);
    if ((duty > 0u) && (pulse == 0u)) {
        pulse = 1u;
    }
    if ((duty < 100u) && (pulse >= s_arr)) {
        pulse = s_arr - 1u;
    }

    switch (ch) {
    case 0: TIM_SetCompare1(TIM2, pulse); break;
    case 1: TIM_SetCompare2(TIM2, pulse); break;
    case 2: TIM_SetCompare3(TIM2, pulse); break;
    default: TIM_SetCompare4(TIM2, pulse); break;
    }
}

uint8_t fan_pwm_get_duty(uint8_t ch)
{
    if (ch >= FAN_CH_NUM) {
        return 0;
    }
    return s_duty[ch];
}
