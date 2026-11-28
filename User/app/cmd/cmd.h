/********************************** (C) COPYRIGHT *******************************
 * File Name          : cmd.h
 * Description        : 上位机文本命令（USB-CDC 下行）
 *                      sel=hub → 彩虹灯 + 风扇呼吸；sel=mb → 灯与风扇均复制主板
 *******************************************************************************/
#ifndef __CMD_H
#define __CMD_H

#include "ch32x035.h"

void cmd_init(void);
void cmd_feed_byte(uint8_t ch);

#endif
