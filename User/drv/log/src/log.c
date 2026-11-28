/********************************** (C) COPYRIGHT *******************************
 * File Name          : log.c
 * Description        : 环缓冲 + USART3 TX 中断发送，接口风格参照 LABW task_log
 *                      TX 引脚: PB3 (USART3 默认映射)
 *******************************************************************************/
#include "log.h"

#if (LOG_LEVEL != LOG_LEVEL_NONE)

#include "tick.h"
#include "stdarg.h"
#include "stdio.h"
#include "string.h"

static uint8_t buf[LOG_BUF_SIZE];
static volatile uint16_t rd;
static volatile uint16_t wr;
static volatile uint8_t  tx_busy;
static const char level_ch[LOG_LEVEL_DEBUG + 1] = {'E', 'W', 'I', 'D'};

static void usart3_hw_init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    USART_InitTypeDef USART_InitStructure = {0};
    NVIC_InitTypeDef NVIC_InitStructure = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx;
    USART_Init(USART3, &USART_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART3, ENABLE);
}

static void try_start_tx(void)
{
    if (tx_busy || rd == wr)
        return;
    tx_busy = 1;
    USART_SendData(USART3, buf[rd]);
    rd = (uint16_t)((rd + 1U) % LOG_BUF_SIZE);
    USART_ITConfig(USART3, USART_IT_TXE, ENABLE);
}

void log_init(uint32_t baudrate)
{
    rd = wr = 0;
    tx_busy = 0;
    usart3_hw_init(baudrate);
}

void log_poll(void)
{
    try_start_tx();
}

void log_usart_irq_handler(void)
{
    if (USART_GetITStatus(USART3, USART_IT_TXE) != RESET)
    {
        if (rd != wr)
        {
            USART_SendData(USART3, buf[rd]);
            rd = (uint16_t)((rd + 1U) % LOG_BUF_SIZE);
        }
        else
        {
            USART_ITConfig(USART3, USART_IT_TXE, DISABLE);
            tx_busy = 0;
        }
    }
}

static uint16_t free_space(void)
{
    if (wr >= rd)
        return (uint16_t)(LOG_BUF_SIZE - 1U - (wr - rd));
    return (uint16_t)(rd - wr - 1U);
}

static void put_bytes(const char *s, int len)
{
    int i;
    for (i = 0; i < len; i++)
    {
        if (free_space() == 0)
            break;
        buf[wr] = (uint8_t)s[i];
        wr = (uint16_t)((wr + 1U) % LOG_BUF_SIZE);
    }
}

void log_printf(int8_t level, const char *format, ...)
{
    char tmp[96];
    int n;
    va_list ap;

    if (level > LOG_LEVEL_DEBUG || level < 0)
        return;

    /* tick_init 之前时间戳为 0 */
    n = snprintf(tmp, sizeof(tmp), "<%c> (%lu) ", level_ch[level], (unsigned long)tick_ms());
    if (n > 0)
        put_bytes(tmp, n);

    va_start(ap, format);
    n = vsnprintf(tmp, sizeof(tmp), format, ap);
    va_end(ap);
    if (n > 0)
        put_bytes(tmp, (n < (int)sizeof(tmp)) ? n : (int)sizeof(tmp) - 1);

    put_bytes("\r\n", 2);
    try_start_tx();
}

/* 关中断后轮询 TXE 发完环内数据；USART3 未使能时 TXE 恒为 1，不会卡死 */
static void drain_blocking(void)
{
    while (rd != wr)
    {
        while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET)
        {
        }
        USART_SendData(USART3, buf[rd]);
        rd = (uint16_t)((rd + 1U) % LOG_BUF_SIZE);
    }
}

#endif /* LOG_LEVEL */

void log_assert_fail(const char *file, int line)
{
    __disable_irq();
#if (LOG_LEVEL != LOG_LEVEL_NONE)
    USART_ITConfig(USART3, USART_IT_TXE, DISABLE);
    drain_blocking();
    log_printf(LOG_LEVEL_ERROR, "ASSERT %s:%d", file, line);
    drain_blocking();
#else
    (void)file;
    (void)line;
#endif
    while (1)
    {
    }
}
