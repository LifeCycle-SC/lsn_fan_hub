/********************************** (C) COPYRIGHT *******************************
 * File Name          : fan_in.h
 * Description        : 风扇输入侧
 *   TIM3_CH1/PA6 PWMI 测主板 PWM；PA7 EXTI 测转速；PC14/15=4052；PA4=积木 ADC
 *******************************************************************************/
#ifndef __FAN_IN_H
#define __FAN_IN_H

#include "ch32x035.h"

#define FAN_IN_CH_NUM           4u
#define FAN_IN_STACK_MAX        3u

void fan_in_init(void);
void fan_in_lock_model(void);
void fan_in_process(void);
/* 1=sel=mb 输出跟随主板 PWM；0=sel=hub 由外部呼吸调速，仅测不跟 */
void fan_in_set_follow_mb(uint8_t en);

uint8_t fan_in_get_mb_duty(void);
uint8_t fan_in_get_stack(uint8_t ch);
uint16_t fan_in_get_rpm(uint8_t ch);

void fan_in_tim3_irq_handler(void);
void fan_in_tach_exti_irq_handler(void);

#endif
