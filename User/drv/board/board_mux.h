/********************************** (C) COPYRIGHT *******************************
 * File Name          : board_mux.h
 * Description        : 软件选择 sel=mb 跟随主板 ARGB / sel=hub 演示
 *                      风扇由 TIM3 测主板 PWM 后 TIM2 输出；PC14/15 见 fan_in
 *******************************************************************************/
#ifndef __BOARD_MUX_H
#define __BOARD_MUX_H

#include "ch32x035.h"

void board_mux_init(void);
void board_mux_set_argb_mcu(FunctionalState en);
void board_mux_set_fan_mcu(FunctionalState en);
/* sel: 1=hub 演示彩虹，0=mb 跟随主板 ARGB */
void board_mux_set_sel(uint8_t sel);
uint8_t board_mux_get_sel(void);

#endif
