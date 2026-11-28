/********************************** (C) COPYRIGHT *******************************
 * File Name          : tick.h
 * Description        : 毫秒时间基准 = SysTick 64bit 自由计数 / (HCLK/1000)
 *                      不使用中断：ARGB 发送屏蔽中断期间也不丢时间；
 *                      SysTick 由 Delay_Init 启动；TIM3 用于风扇 PWM 输入捕获
 *******************************************************************************/
#ifndef __TICK_H
#define __TICK_H

#include <stdint.h>

void tick_init(void);
uint32_t tick_ms(void);

#endif /* __TICK_H */
