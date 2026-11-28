/********************************** (C) COPYRIGHT *******************************
 * File Name          : argb_in.c
 * Description        : 主板 ARGB 输入捕获（PIOC）→ 实时喂 argb_stream
 *                      每 5 灯中断排水；PIOC 程序见 ../pioc/ARGB_IN.ASM
 *******************************************************************************/
#include "argb_in.h"
#include "argb.h"
#include "PIOC_SFR.h"
#include <string.h>

static const uint8_t s_pioc_code[] __attribute__((aligned(4))) =
#include "argb_in_inc.h"

#define RING_FIRST          0x20u
#define RING_MASK           0x0Fu
#define PIOC_SFR(addr)      (*(volatile uint8_t *)(PIOC_BASE + (addr)))
#define PIOC_WR_IDX         (PIOC->D8_DATA_REG16)

static uint8_t s_rd;
static volatile uint32_t s_frame_cnt;
static uint8_t s_running;

static void argb_in_drain(uint8_t wr)
{
    if ((wr & (uint8_t)~RING_MASK) != RING_FIRST) {
        return;
    }
    while (s_rd != wr) {
        uint8_t b0, b1, b2;
        uint8_t n;

        n = (uint8_t)((wr - s_rd) & RING_MASK);
        if (n >= 3u) {
            b0 = PIOC_SFR(s_rd);
            b1 = PIOC_SFR(RING_FIRST | ((s_rd + 1u) & RING_MASK));
            b2 = PIOC_SFR(RING_FIRST | ((s_rd + 2u) & RING_MASK));
            argb_stream_push_led(b0, b1, b2);
            s_rd = (uint8_t)(RING_FIRST | ((s_rd + 3u) & RING_MASK));
        } else {
            /* 正常 ARGB 不应出现半灯；丢弃残字节 */
            s_rd = (uint8_t)(RING_FIRST | ((s_rd + 1u) & RING_MASK));
        }
    }
}

void argb_in_irq_handler(void)
{
    do {
        PIOC->D8_CTRL_RD = 0;
        argb_in_drain(PIOC_WR_IDX);

        if ((PIOC->D8_SYS_CFG & RB_DATA_SW_MR) != 0u) {
            (void)PIOC->D8_CTRL_RD;
            argb_stream_frame_end();
            s_frame_cnt++;
            s_rd = RING_FIRST;
        }
    } while ((PIOC->D8_SYS_CFG & RB_INT_REQ) != 0u);
}

void argb_in_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOC, ENABLE);

    GPIO_PinRemapConfig(GPIO_Remap_SWJ_Disable, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_18;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    PIOC->D8_SYS_CFG = RB_MST_RESET | RB_MST_IO_EN0;
    memcpy((uint8_t *)PIOC_SRAM_BASE, s_pioc_code, sizeof(s_pioc_code));

    NVIC_SetPriority(PIOC_IRQn, (0u << 7));
    NVIC_SetPriority(USBFS_IRQn, (1u << 7));
    NVIC_DisableIRQ(PIOC_IRQn);
    s_running = 0;
    s_frame_cnt = 0;
}

void argb_in_start(void)
{
    if (s_running != 0u) {
        return;
    }

    NVIC_DisableIRQ(PIOC_IRQn);
    PIOC->D8_SYS_CFG = RB_MST_RESET | RB_MST_IO_EN0;
    s_rd = RING_FIRST;
    argb_stream_start();
    PIOC->D8_SYS_CFG = RB_MST_CLK_GATE | RB_MST_IO_EN0;
    NVIC_EnableIRQ(PIOC_IRQn);
    s_running = 1u;
}

void argb_in_stop(void)
{
    if (s_running == 0u) {
        return;
    }

    NVIC_DisableIRQ(PIOC_IRQn);
    PIOC->D8_SYS_CFG = RB_MST_RESET | RB_MST_IO_EN0;
    argb_stream_stop();
    s_running = 0;
}

uint32_t argb_in_get_frame_count(void)
{
    return s_frame_cnt;
}
