/********************************** (C) COPYRIGHT *******************************
 * File Name          : ch32x035_it.c
 * Description        : 中断服务；统一在 PB4 打探针脉冲供示波器观察
 *******************************************************************************/
#include "ch32x035_it.h"
#include "argb.h"
#include "argb_in.h"
#include "fan_in.h"
#include "log.h"
#include "ch32x035_usbfs_device.h"

#define IRQ_TRACE_PIN   GPIO_Pin_4
#define IRQ_TRACE_PORT  GPIOB

static volatile uint8_t s_irq_depth;

void NMI_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void HardFault_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void USART3_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void PIOC_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void USBFS_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM3_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void EXTI7_0_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void DMA1_Channel2_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void irq_trace_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_ResetBits(IRQ_TRACE_PORT, IRQ_TRACE_PIN);
    GPIO_InitStructure.GPIO_Pin = IRQ_TRACE_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(IRQ_TRACE_PORT, &GPIO_InitStructure);
    s_irq_depth = 0;
}

void irq_trace_enter(void)
{
    if (s_irq_depth == 0u) {
        IRQ_TRACE_PORT->BSHR = IRQ_TRACE_PIN;
    }
    s_irq_depth++;
}

void irq_trace_leave(void)
{
    if (s_irq_depth != 0u) {
        s_irq_depth--;
    }
    if (s_irq_depth == 0u) {
        IRQ_TRACE_PORT->BCR = IRQ_TRACE_PIN;
    }
}

void NMI_Handler(void)
{
    irq_trace_enter();
    while (1) {
    }
}

void HardFault_Handler(void)
{
    irq_trace_enter();
    NVIC_SystemReset();
    while (1) {
    }
}

void USART3_IRQHandler(void)
{
    irq_trace_enter();
    log_usart_irq_handler();
    irq_trace_leave();
}

void PIOC_IRQHandler(void)
{
    irq_trace_enter();
    argb_in_irq_handler();
    irq_trace_leave();
}

void USBFS_IRQHandler(void)
{
    irq_trace_enter();
    USBFS_IRQHandler_body();
    irq_trace_leave();
}

void TIM3_IRQHandler(void)
{
    irq_trace_enter();
    fan_in_tim3_irq_handler();
    irq_trace_leave();
}

void EXTI7_0_IRQHandler(void)
{
    irq_trace_enter();
    fan_in_tach_exti_irq_handler();
    irq_trace_leave();
}

void DMA1_Channel2_IRQHandler(void)
{
    irq_trace_enter();
    argb_stream_dma_irq_handler();
    irq_trace_leave();
}
