/********************************** (C) COPYRIGHT *******************************
 * File Name          : main.c
 * Description        : FAN_HUB CH32X035G8U6
 *   - 4 路 ARGB：TIM1 PB9/10/11/12（PWM+DMA）
 *   - sel=mb：ARGB+风扇 PWM 均复制主板；sel=hub：彩虹灯 + 风扇呼吸调速
 *   - 主板 ARGB：PC18 PIOC；风扇 PWM 入：TIM3_CH1/PA6；出：TIM2 PA0~3 @25kHz
 *   - 转速/积木：4052←PC14/15 轮询 4 路，转速 PA7 EXTI；
 *     积木下拉在 ARGB 线，4052→PA4（板上 10k 上拉），须在 TIM1/2 推挽前浮空采样
 *   - USART3_TX PB3 日志；PB0 状态灯 1Hz
 *******************************************************************************/
#include "app_config.h"
#include "argb.h"
#include "argb_in.h"
#include "board_mux.h"
#include "ch32x035_it.h"
#include "cmd.h"
#include "debug.h"
#include "fan_in.h"
#include "fan_pwm.h"
#include "log.h"
#include "status_led.h"
#include "tick.h"
#include "UART.h"
#include "ch32x035_usbfs_device.h"

#define DEMO_STEP_MS        50U
#define FOLLOW_STAT_MS      1000U
#define FAN_DUTY_MAX        100U

static void boot_info(void);
static void mode_process(void);
static void argb_demo_process(void);
static void fan_breath_process(void);

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
    SystemCoreClockUpdate();
    Delay_Init();
    tick_init();
    irq_trace_init(); /* PB4：所有 IRQ 期间高电平 */
    log_init(LOG_USART_BAUD);

    board_mux_init();
    status_led_init();
    fan_in_init();

    /* 积木电阻在 ARGB 网：先浮空采样，再开 TIM2/TIM1 推挽 */
    Delay_Ms(100);
    fan_in_lock_model();

    fan_pwm_init();
    argb_init();
    argb_in_init();
    cmd_init();

    UART2_Init(1, DEF_UARTx_BAUDRATE, DEF_UARTx_STOPBIT, DEF_UARTx_PARITY);
    USBFS_RCC_Init();
    USBFS_Device_Init(ENABLE, PWR_VDD_SupplyVoltage());

    boot_info();
    while (1)
    {
        UART2_DataTx_Deal();
        UART2_DataRx_Deal();
        mode_process();
        fan_in_process(); /* 转速/积木始终跑；跟速仅 sel=mb */
        log_poll();
        status_led_blink_process();
    }
}

static void boot_info(void)
{
    uint8_t ch;

    LOGI("FAN_HUB CH32X035G8U6");
    LOGI("SYSCLK=%lu", (unsigned long)SystemCoreClock);
    LOGI("ChipID=%08lX", (unsigned long)DBGMCU_GetCHIPID());
    LOGI("USB-CDC: sel=mb (copy MB) / sel=hub (rainbow+fan breath)");
    LOGI("fan cfg: 10k/20k/30k pulldown = 1/2/3 fans per port");
    for (ch = 0; ch < FAN_IN_CH_NUM; ch++) {
        LOGI("fan%u stack=%u", ch, fan_in_get_stack(ch));
    }
}

static void mode_process(void)
{
    static uint8_t s_mode = 0xFFU;
    uint8_t sel = board_mux_get_sel();

    if (sel != s_mode) {
        s_mode = sel;
        if (sel == 0U) {
            /* mb：灯+风扇都跟主板 */
            fan_in_set_follow_mb(1);
            argb_in_start();
        } else {
            /* hub：彩虹 + 呼吸调速 */
            fan_in_set_follow_mb(0);
            argb_in_stop();
        }
    }

    if (sel == 0U) {
        /* 跟随全在 PIOC/DMA 中断；此处刷帧统计日志 */
        argb_stream_poll_log();
#if (LOG_LEVEL >= LOG_LEVEL_DEBUG)
        {
            static uint32_t s_stat_ms;
            static uint32_t s_stat_cnt;
            uint32_t now = tick_ms();
            if ((uint32_t)(now - s_stat_ms) >= FOLLOW_STAT_MS) {
                uint32_t cnt = argb_in_get_frame_count();
                LOGD("follow fps=%lu", (unsigned long)(cnt - s_stat_cnt));
                s_stat_cnt = cnt;
                s_stat_ms = now;
            }
        }
#endif
    } else {
        argb_demo_process();
        fan_breath_process();
    }
}

static void argb_demo_process(void)
{
    static uint32_t s_last_ms;
    static uint16_t s_hue;
    uint32_t now = tick_ms();
    uint8_t ch;

    if ((uint32_t)(now - s_last_ms) < DEMO_STEP_MS)
        return;
    s_last_ms = now;

    for (ch = 0; ch < ARGB_CH_NUM; ch++)
        argb_show_rainbow(ch, (uint16_t)(s_hue + ch * 90U));
    argb_sync_all();
    s_hue = (uint16_t)((s_hue + 3U) % 360U);
}

/* hub：0↔100 三角呼吸，约 10s 一个来回 */
static void fan_breath_process(void)
{
    static uint32_t s_last_ms;
    static uint8_t s_duty;
    static int8_t s_dir = 1;
    uint32_t now = tick_ms();
    uint8_t ch;

    if ((uint32_t)(now - s_last_ms) < DEMO_STEP_MS)
        return;
    s_last_ms = now;

    for (ch = 0; ch < FAN_CH_NUM; ch++)
        fan_pwm_set_duty(ch, s_duty);

    if (s_dir > 0) {
        if (s_duty >= FAN_DUTY_MAX)
            s_dir = -1;
        else
            s_duty++;
    } else {
        if (s_duty == 0U)
            s_dir = 1;
        else
            s_duty--;
    }
}

