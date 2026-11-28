/********************************** (C) COPYRIGHT *******************************
 * File Name          : log.h
 * Description        : 仿 LABW task_log 的轻量串口日志（无 FreeRTOS）
 *                      硬件: USART3 TX = PB3
 *                      格式: <I> (毫秒时间戳) 内容
 *******************************************************************************/
#ifndef __LOG_H
#define __LOG_H

#include "app_config.h"

#if (LOG_LEVEL > LOG_LEVEL_NONE)
void log_init(uint32_t baudrate);
void log_poll(void);
/* 命名为 log_printf，避免与 libm 的 log() 冲突 */
void log_printf(int8_t level, const char *format, ...);
void log_usart_irq_handler(void);
#else
#define log_init(b) ((void) 0)
#define log_poll() ((void) 0)
#define log_printf(level, format, ...) ((void) 0)
#define log_usart_irq_handler() ((void) 0)
#endif

#if (LOG_LEVEL >= LOG_LEVEL_DEBUG)
#define LOGD(fmt, ...) log_printf(LOG_LEVEL_DEBUG, fmt, ##__VA_ARGS__)
#else
#define LOGD(fmt, ...) ((void) 0)
#endif
#if (LOG_LEVEL >= LOG_LEVEL_INFO)
#define LOGI(fmt, ...) log_printf(LOG_LEVEL_INFO, fmt, ##__VA_ARGS__)
#else
#define LOGI(fmt, ...) ((void) 0)
#endif
#if (LOG_LEVEL >= LOG_LEVEL_WARN)
#define LOGW(fmt, ...) log_printf(LOG_LEVEL_WARN, fmt, ##__VA_ARGS__)
#else
#define LOGW(fmt, ...) ((void) 0)
#endif
#if (LOG_LEVEL >= LOG_LEVEL_ERROR)
#define LOGE(fmt, ...) log_printf(LOG_LEVEL_ERROR, fmt, ##__VA_ARGS__)
#else
#define LOGE(fmt, ...) ((void) 0)
#endif

/* 断言失败：关中断、阻塞刷出日志与 文件:行 后停机（不受 LOG_LEVEL 影响） */
void log_assert_fail(const char *file, int line) __attribute__((noreturn));
#define LOG_ASSERT(x)                           \
    do                                          \
    {                                           \
        if (!(x))                               \
            log_assert_fail(__FILE__, __LINE__);\
    } while (0)

#endif /* __LOG_H */
