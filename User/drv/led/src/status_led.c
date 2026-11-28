/********************************** (C) COPYRIGHT *******************************
 * File Name          : status_led.c
 * Description        : 状态灯 1Hz 闪烁（亮 0.5s / 灭 0.5s），PB0 未接 TIM 通道
 *******************************************************************************/
#include "status_led.h"
#include "tick.h"

#define BLINK_HALF_MS   500U

static uint8_t  s_on;
static uint32_t s_next_ms;

void status_led_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_ResetBits(STATUS_LED_PORT, STATUS_LED_PIN);
    GPIO_InitStructure.GPIO_Pin = STATUS_LED_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(STATUS_LED_PORT, &GPIO_InitStructure);

    s_on = 0;
    s_next_ms = tick_ms() + BLINK_HALF_MS;
}

void status_led_blink_process(void)
{
    uint32_t now = tick_ms();

    if ((int32_t)(now - s_next_ms) < 0)
        return;
    /* 按计划时刻推进，主循环抖动不累积 */
    s_next_ms += BLINK_HALF_MS;
    if ((int32_t)(now - s_next_ms) >= 0)
        s_next_ms = now + BLINK_HALF_MS;

    s_on ^= 1U;
    GPIO_WriteBit(STATUS_LED_PORT, STATUS_LED_PIN, s_on ? Bit_SET : Bit_RESET);
}
