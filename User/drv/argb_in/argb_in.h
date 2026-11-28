/********************************** (C) COPYRIGHT *******************************
 * File Name          : argb_in.h
 * Description        : 主板 ARGB 输入捕获（PIOC，IO0 = PC18）
 *                      每 5 灯中断 → 排水入 FIFO 喂 TIM1 乒乓 DMA；帧结束补复位
 *                      PC18 为 SWDIO，初始化后 SWD 不可用，需用 USB ISP 下载
 *******************************************************************************/
#ifndef __ARGB_IN_H
#define __ARGB_IN_H

#include "ch32x035.h"

void argb_in_init(void);
void argb_in_start(void);
void argb_in_stop(void);
void argb_in_irq_handler(void);
uint32_t argb_in_get_frame_count(void);

#endif
