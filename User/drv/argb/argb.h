/********************************** (C) COPYRIGHT *******************************
 * File Name          : argb.h
 * Description        : 4路独立 ARGB(WS2812) — TIM1 PWM+DMA
 *                      PB9/PB10/PB11/PB12 = CH1~CH4
 *                      演示：整帧编码阻塞发送；跟随：名义800k，环预填+FIFO存货开传
 *******************************************************************************/
#ifndef __ARGB_H
#define __ARGB_H

#include "ch32x035.h"

/* 演示模式每路灯珠数量 */
#ifndef ARGB_LED_NUM
#define ARGB_LED_NUM        100
#endif

#define ARGB_CH_NUM         4

void argb_init(void);
void argb_set_pixel(uint8_t ch, uint16_t index, uint8_t r, uint8_t g, uint8_t b);
void argb_fill(uint8_t ch, uint8_t r, uint8_t g, uint8_t b);
void argb_clear(uint8_t ch);
void argb_show_rainbow(uint8_t ch, uint16_t hue_offset);
void argb_sync(uint8_t ch);
void argb_sync_all(void);

/* —— 跟随流水线（主循环不管）—— */
void argb_stream_start(void);
void argb_stream_stop(void);
void argb_stream_push_led(uint8_t b0, uint8_t b1, uint8_t b2);
void argb_stream_frame_end(void);
void argb_stream_dma_irq_handler(void);
uint8_t argb_stream_is_active(void);
/* 主循环调用：打印上一帧跟随统计（欠载/停机时 FIFO 等） */
void argb_stream_poll_log(void);

#endif
