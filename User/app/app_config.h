/********************************** (C) COPYRIGHT *******************************
 * File Name          : app_config.h
 * Description        : FAN_HUB 板级与应用配置
 *******************************************************************************/
#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#include "ch32x035.h"
#include <stdint.h>

/*------------------------------ 硬件引脚 ------------------------------*/
/* ARGB: TIM1 PartialRemap2 CH1~4 = PB9/PB10/PB11/PB12（drv/argb） */
/* 风扇 PWM 出: TIM2 CH1~4 = PA0/PA1/PA2/PA3 @25kHz（drv/fan） */
/* 风扇 PWM 入: TIM3_CH1/PA6 PWMI（飞线）；转速 PA7 EXTI */
/* 转速/积木: 74HC4052 ← PC14/PC15；积木 ADC=PA4 */
/* 主板 ARGB 输入: PC18 = PIOC IO0（drv/argb_in），占用 SWDIO，SWD 关闭；需外部下拉 */
/* 中断示波器探针: PB4 推挽，任意 IRQ 期间高电平（ch32x035_it.c） */
/* USBFS: PC16=DM, PC17=DP（USB-CDC 收 sel=mb/hub） */
/* Log: USART3_TX = PB3 */

/* 状态灯 PB0（未接 TIM 通道，软件 1Hz 闪烁） */
#define STATUS_LED_PORT             GPIOB
#define STATUS_LED_PIN              GPIO_Pin_0

/*------------------------------ Log（仿 LABW task_log，无 RTOS）----------*/
#define LOG_LEVEL_NONE              (-1)
#define LOG_LEVEL_ERROR             0
#define LOG_LEVEL_WARN              1
#define LOG_LEVEL_INFO              2
#define LOG_LEVEL_DEBUG             3

#ifndef LOG_LEVEL
#define LOG_LEVEL                   LOG_LEVEL_DEBUG
#endif

#define LOG_BUF_SIZE                256U
#define LOG_USART_BAUD              115200U

#endif /* __APP_CONFIG_H */
