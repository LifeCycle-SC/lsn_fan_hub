/********************************** (C) COPYRIGHT *******************************
 * File Name          : status_led.h
 * Description        : 状态灯（GPIO，高电平点亮）1Hz 闪烁
 *******************************************************************************/
#ifndef __STATUS_LED_H
#define __STATUS_LED_H

#include "app_config.h"

void status_led_init(void);
/* 主循环中周期性调用，实现 1Hz 闪烁 */
void status_led_blink_process(void);

#endif
