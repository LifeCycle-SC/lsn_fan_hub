/********************************** (C) COPYRIGHT *******************************
 * File Name          : tick.c
 * Description        : 读 SysTick 64bit 计数换算毫秒，调用前需 Delay_Init
 *******************************************************************************/
#include "tick.h"
#include "ch32x035.h"
#include "debug.h"

static uint32_t s_cycles_per_ms;

void tick_init(void)
{
    s_cycles_per_ms = SystemCoreClock / 1000u;
}

uint32_t tick_ms(void)
{
    if (s_cycles_per_ms == 0u)
        return 0;
    return (uint32_t)(Delay_GetCycles() / s_cycles_per_ms);
}
