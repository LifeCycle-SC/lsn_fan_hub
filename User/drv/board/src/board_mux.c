/********************************** (C) COPYRIGHT *******************************
 * File Name          : board_mux.c
 * Description        : 软件 sel（sel=mb 跟随 / sel=hub 演示）
 *                      PC14/PC15 已改作 74HC4052，由 fan_in 驱动
 *                      ARGB 硬件复用固定走 MCU（PIOC 捕获后转发）
 *******************************************************************************/
#include "board_mux.h"

static uint8_t s_sel = 0; /* 默认 mb 跟随主板 */

void board_mux_init(void)
{
    s_sel = 0;
}

void board_mux_set_argb_mcu(FunctionalState en)
{
    (void)en;
}

void board_mux_set_fan_mcu(FunctionalState en)
{
    (void)en;
}

void board_mux_set_sel(uint8_t sel)
{
    s_sel = (sel != 0u) ? 1u : 0u;
}

uint8_t board_mux_get_sel(void)
{
    return s_sel;
}
