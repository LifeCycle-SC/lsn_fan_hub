/********************************** (C) COPYRIGHT *******************************
 * File Name          : ch32x035_it.h
 * Description        : 中断向量与 PB4 示波器探针
 *******************************************************************************/
#ifndef __CH32X035_IT_H
#define __CH32X035_IT_H

#include "debug.h"

/* PB4 推挽：任意 IRQ 期间拉高（支持嵌套计数） */
void irq_trace_init(void);
void irq_trace_enter(void);
void irq_trace_leave(void);

#endif
