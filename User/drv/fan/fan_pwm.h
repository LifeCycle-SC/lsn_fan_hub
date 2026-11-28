/********************************** (C) COPYRIGHT *******************************
 * File Name          : fan_pwm.h
 * Description        : 4路风扇 PWM — TIM2 PA0/PA1/PA2/PA3
 *                      Intel 4-wire: 25kHz；负占空比(低电平占比)决定转速
 *******************************************************************************/
#ifndef __FAN_PWM_H
#define __FAN_PWM_H

#include "ch32x035.h"

#define FAN_CH_NUM          4
#define FAN_PWM_HZ          25000u

void fan_pwm_init(void);
/* duty: 0~100，负占空比，越大转速越高 */
void fan_pwm_set_duty(uint8_t ch, uint8_t duty);
uint8_t fan_pwm_get_duty(uint8_t ch);

#endif
