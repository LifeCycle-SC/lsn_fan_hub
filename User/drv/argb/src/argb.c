/********************************** (C) COPYRIGHT *******************************
 * File Name          : argb.c
 * Description        : TIM1 四路 PWM+DMA 驱动 WS2812
 *                      演示：Update/整帧阻塞发送
 *                      跟随：名义 800kHz；DMA 环预填 + FIFO 存货够再 kick
 *******************************************************************************/
#include "argb.h"
#include "ch32x035.h"
#include "log.h"

/* 名义 800kHz：TIM 时基 8MHz，ARR=9 → 1.25us/bit（HSI 误差不主动改分频） */
#define ARGB_CODE_0 3u
#define ARGB_CODE_1 7u
#define ARGB_RESET_LEN 120u
#define ARGB_BUF_LEN ((ARGB_LED_NUM) * 24u + (ARGB_RESET_LEN))

/*
 * 跟随（循环 DMA）：
 *   DMA 环 20 灯预填；再攒 STREAM_START_FIFO 灯存货后才 kick。
 *   HT/TC 按 FIFO 回填。凑不满半区 → 余量清 0，endmark=本侧；
 *   异侧中断：该半区整段填 0（防关 DMA 偏晚环回重发旧数据）；
 *   同侧再中断 → 停 DMA。
 */

#define STREAM_LED_WORDS 24u
#define STREAM_LEDS_TOTAL 20u
#define STREAM_LEDS_HALF (STREAM_LEDS_TOTAL / 2u)
#define STREAM_HALF_WORDS (STREAM_LEDS_HALF * STREAM_LED_WORDS)
#define STREAM_BUF_WORDS (STREAM_LEDS_TOTAL * STREAM_LED_WORDS)
#define STREAM_START_FIFO 10u /* 开传前额外 FIFO 存货（环外）；压力测试 */
#define STREAM_FIFO_DEPTH 160u

#if STREAM_BUF_WORDS > ARGB_BUF_LEN
#error stream circular buf exceeds s_pwm_buf
#endif

#define ARGB_DMA_UP DMA1_Channel5
#define ARGB_DMA_CC1 DMA1_Channel2
#define ARGB_DMA_CC2 DMA1_Channel3
#define ARGB_DMA_CC3 DMA1_Channel6
#define ARGB_DMA_CC4 DMA1_Channel4

#define ARGB_DMA_CC_ALL (TIM_DMA_CC1 | TIM_DMA_CC2 | TIM_DMA_CC3 | TIM_DMA_CC4)
#define ARGB_DMA_TC_ALL                                                        \
  (DMA1_FLAG_TC2 | DMA1_FLAG_TC3 | DMA1_FLAG_TC6 | DMA1_FLAG_TC4)
#define ARGB_DMA_CLR_CC                                                        \
  (DMA1_FLAG_TC2 | DMA1_FLAG_HT2 | DMA1_FLAG_TE2 | DMA1_FLAG_GL2 |             \
   DMA1_FLAG_TC3 | DMA1_FLAG_HT3 | DMA1_FLAG_TE3 | DMA1_FLAG_GL3 |             \
   DMA1_FLAG_TC6 | DMA1_FLAG_HT6 | DMA1_FLAG_TE6 | DMA1_FLAG_GL6 |             \
   DMA1_FLAG_TC4 | DMA1_FLAG_HT4 | DMA1_FLAG_TE4 | DMA1_FLAG_GL4)

static uint8_t s_pixel[ARGB_CH_NUM][ARGB_LED_NUM][3];
static uint16_t s_pwm_buf[ARGB_BUF_LEN];

#define s_stream_buf s_pwm_buf

static uint8_t s_fifo[STREAM_FIFO_DEPTH][3];
static volatile uint16_t s_fifo_rd;
static volatile uint16_t s_fifo_wr;
/* uint32：RV 无原生 16 位 AMO，半字会链到缺失的 __atomic_*_2 */
static volatile uint32_t s_fifo_n; /* 仅经 __atomic_* 访问 */
static volatile uint16_t s_prefill_pos; /* 开传前写入 s_stream_buf 的 halfword 偏移 */
#define ENDMARK_NONE 0u
#define ENDMARK_HT 1u /* 欠载发生在半区0，下次 HT 停 */
#define ENDMARK_TC 2u /* 欠载发生在半区1，下次 TC 停 */

static volatile uint8_t s_stream_en;
static volatile uint8_t s_dma_on;
static volatile uint8_t s_dma_ready; /* 循环 DMA 已配置，仅待 kick */
static volatile uint8_t s_endmark;   /* ENDMARK_* */
static volatile uint8_t s_saw_led;

/* 跟随诊断：IRQ 只记账，主循环 poll 打印 */
#define DBG_F_UNDER 0x01u   /* 发生过欠载 endmark */
#define DBG_F_LOST 0x02u    /* finish 时 FIFO 仍有灯（置 mark 后晚到被清） */
#define DBG_F_SHORT 0x04u   /* 未攒满存货就 frame_end 短帧 kick */
#define DBG_F_OVF 0x08u     /* FIFO 写满丢灯 */
static volatile uint16_t s_dbg_push;       /* 本帧 push 灯数 */
static volatile uint16_t s_dbg_fill;       /* fill_half 取走灯数 */
static volatile uint16_t s_dbg_kick_push;  /* kick 时已 push */
static volatile uint16_t s_dbg_min_fifo;   /* dma 期间 fifo_n 最小值 */
static volatile uint8_t s_dbg_und_mark;    /* 欠载侧 HT/TC */
static volatile uint8_t s_dbg_und_filled;  /* 欠载时本半区取到几灯 */
static volatile uint16_t s_dbg_und_fifo;   /* 欠载填半区前 fifo_n */
static volatile uint16_t s_dbg_fin_fifo;   /* finish 清 FIFO 前剩余 */
static volatile uint16_t s_dbg_fin_push;
static volatile uint16_t s_dbg_fin_fill;
static volatile uint8_t s_dbg_flags;
static volatile uint8_t s_dbg_pending;

static DMA_Channel_TypeDef *const s_dma_cc[ARGB_CH_NUM] = {
    ARGB_DMA_CC1, ARGB_DMA_CC2, ARGB_DMA_CC3, ARGB_DMA_CC4};

static uint32_t argb_ccr_addr(uint8_t ch) {
  switch (ch) {
  case 0:
    return (uint32_t)&TIM1->CH1CVR;
  case 1:
    return (uint32_t)&TIM1->CH2CVR;
  case 2:
    return (uint32_t)&TIM1->CH3CVR;
  default:
    return (uint32_t)&TIM1->CH4CVR;
  }
}

static void argb_idle_all_ccr(void) {
  TIM1->CH1CVR = 0;
  TIM1->CH2CVR = 0;
  TIM1->CH3CVR = 0;
  TIM1->CH4CVR = 0;
}

static void argb_stop(void) {
  /* 预装载开启时写 CCR 后需 Update 才进影子，避免停在最后一拍高电平 */
  argb_idle_all_ccr();
  TIM_GenerateEvent(TIM1, TIM_EventSource_Update);
  TIM_Cmd(TIM1, DISABLE);
  TIM1->CNT = 0;
  argb_idle_all_ccr();
}

static void argb_dma_init_ch(DMA_Channel_TypeDef *dma, uint32_t paddr) {
  DMA_InitTypeDef DMA_InitStructure = {0};

  DMA_DeInit(dma);
  DMA_InitStructure.DMA_PeripheralBaseAddr = paddr;
  DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)s_pwm_buf;
  DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralDST;
  DMA_InitStructure.DMA_BufferSize = ARGB_BUF_LEN;
  DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
  DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
  DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
  DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
  DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
  DMA_InitStructure.DMA_Priority = DMA_Priority_VeryHigh;
  DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
  DMA_Init(dma, &DMA_InitStructure);
  DMA_Cmd(dma, DISABLE);
}

static void argb_encode_byte_to(uint16_t *dst, uint8_t color) {
  uint8_t b;

  for (b = 0; b < 8u; b++) {
    dst[b] = (color & (uint8_t)(0x80u >> b)) ? ARGB_CODE_1 : ARGB_CODE_0;
  }
}

static uint16_t argb_encode_bytes(const uint8_t *src, uint16_t len) {
  uint16_t i, k;
  uint16_t n;

  if (len > ARGB_LED_NUM * 3u) {
    len = ARGB_LED_NUM * 3u;
  }

  k = 0;
  for (i = 0; i < len; i++) {
    argb_encode_byte_to(&s_pwm_buf[k], src[i]);
    k = (uint16_t)(k + 8u);
  }
  n = (uint16_t)(k + ARGB_RESET_LEN);
  while (k < n) {
    s_pwm_buf[k++] = 0;
  }
  return n;
}

static void argb_send_buf(uint8_t ch, uint16_t count) {
  argb_stop();

  NVIC_DisableIRQ(USBFS_IRQn);
  NVIC_DisableIRQ(USART3_IRQn);
  NVIC_DisableIRQ(DMA1_Channel2_IRQn);

  TIM_DMACmd(TIM1, ARGB_DMA_CC_ALL, DISABLE);
  TIM_DMACmd(TIM1, TIM_DMA_Update, ENABLE);

  DMA_Cmd(ARGB_DMA_UP, DISABLE);
  DMA_ITConfig(ARGB_DMA_CC1, DMA_IT_TC, DISABLE);
  DMA_ClearFlag(DMA1_FLAG_TC5 | DMA1_FLAG_HT5 | DMA1_FLAG_TE5 | DMA1_FLAG_GL5);

  ARGB_DMA_UP->PADDR = argb_ccr_addr(ch);
  ARGB_DMA_UP->MADDR = (uint32_t)s_pwm_buf;
  DMA_SetCurrDataCounter(ARGB_DMA_UP, count);

  DMA_Cmd(ARGB_DMA_UP, ENABLE);
  TIM_Cmd(TIM1, ENABLE);

  while (DMA_GetFlagStatus(DMA1_FLAG_TC5) == RESET) {
  }

  DMA_Cmd(ARGB_DMA_UP, DISABLE);
  DMA_ClearFlag(DMA1_FLAG_TC5);
  argb_stop();

  NVIC_EnableIRQ(USART3_IRQn);
  NVIC_EnableIRQ(USBFS_IRQn);
}

/* 单写(PIOC)单读(DMA)：用原子增减 n，避免 n++/n-- 读改写互相覆盖 */
static void stream_fifo_put(uint8_t b0, uint8_t b1, uint8_t b2) {
  if (__atomic_load_n(&s_fifo_n, __ATOMIC_RELAXED) >= STREAM_FIFO_DEPTH) {
    s_dbg_flags = (uint8_t)(s_dbg_flags | DBG_F_OVF);
    return;
  }
  s_fifo[s_fifo_wr][0] = b0;
  s_fifo[s_fifo_wr][1] = b1;
  s_fifo[s_fifo_wr][2] = b2;
  s_fifo_wr++;
  if (s_fifo_wr >= STREAM_FIFO_DEPTH) {
    s_fifo_wr = 0;
  }
  /* 数据与 wr 先可见，再 release 发布计数 */
  __atomic_fetch_add(&s_fifo_n, 1u, __ATOMIC_RELEASE);
}

static uint8_t stream_fifo_get(uint8_t *b0, uint8_t *b1, uint8_t *b2) {
  if (__atomic_load_n(&s_fifo_n, __ATOMIC_ACQUIRE) == 0u) {
    return 0;
  }
  *b0 = s_fifo[s_fifo_rd][0];
  *b1 = s_fifo[s_fifo_rd][1];
  *b2 = s_fifo[s_fifo_rd][2];
  s_fifo_rd++;
  if (s_fifo_rd >= STREAM_FIFO_DEPTH) {
    s_fifo_rd = 0;
  }
  __atomic_fetch_sub(&s_fifo_n, 1u, __ATOMIC_ACQ_REL);
  return 1u;
}

static void stream_pad_zero_half(uint8_t half) {
  uint16_t i;
  uint16_t base = (uint16_t)half * STREAM_HALF_WORDS;

  for (i = 0; i < STREAM_HALF_WORDS; i++) {
    s_stream_buf[base + i] = 0;
  }
}

/* 有灯编码写入；不够则剩余填 0。返回取到的灯数 */
static uint16_t stream_fill_half(uint8_t half) {
  uint16_t led;
  uint16_t filled = 0;
  uint16_t base = (uint16_t)half * STREAM_HALF_WORDS;

  for (led = 0; led < STREAM_LEDS_HALF; led++) {
    uint8_t b0, b1, b2;
    uint16_t off = (uint16_t)(led * STREAM_LED_WORDS);

    if (stream_fifo_get(&b0, &b1, &b2) != 0u) {
      argb_encode_byte_to(&s_stream_buf[base + off], b0);
      argb_encode_byte_to(&s_stream_buf[base + off + 8u], b1);
      argb_encode_byte_to(&s_stream_buf[base + off + 16u], b2);
      filled++;
      s_dbg_fill++;
    } else {
      uint16_t k;
      for (k = off; k < STREAM_HALF_WORDS; k++) {
        s_stream_buf[base + k] = 0;
      }
      break;
    }
  }
  return filled;
}

/* 在非 PIOC 路径调用：配好循环 DMA，先不使能 */
static void stream_prepare_circular(void) {
  DMA_InitTypeDef DMA_InitStructure = {0};
  uint8_t i;

  argb_stop();

  TIM_DMACmd(TIM1, TIM_DMA_Update, DISABLE);
  TIM_DMACmd(TIM1, ARGB_DMA_CC_ALL, ENABLE);

  for (i = 0; i < ARGB_CH_NUM; i++) {
    DMA_Cmd(s_dma_cc[i], DISABLE);
    DMA_DeInit(s_dma_cc[i]);
    DMA_InitStructure.DMA_PeripheralBaseAddr = argb_ccr_addr(i);
    DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)s_stream_buf;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralDST;
    DMA_InitStructure.DMA_BufferSize = STREAM_BUF_WORDS;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;
    DMA_InitStructure.DMA_Priority = DMA_Priority_VeryHigh;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(s_dma_cc[i], &DMA_InitStructure);
    DMA_ITConfig(s_dma_cc[i], DMA_IT_HT | DMA_IT_TC, DISABLE);
  }

  DMA_ClearFlag(ARGB_DMA_CLR_CC);
  DMA_ITConfig(ARGB_DMA_CC1, DMA_IT_HT | DMA_IT_TC, ENABLE);
  s_dma_ready = 1u;
}

/* PIOC IRQ 可调用：只拉 CCR / 清旗 / 开 DMA+TIM */
static void stream_kick_circular(void) {
  uint8_t i;

  if (s_dma_ready == 0u) {
    stream_prepare_circular();
  }

  argb_stop();
  TIM1->CH1CVR = s_stream_buf[0];
  TIM1->CH2CVR = s_stream_buf[0];
  TIM1->CH3CVR = s_stream_buf[0];
  TIM1->CH4CVR = s_stream_buf[0];
  TIM_GenerateEvent(TIM1, TIM_EventSource_Update);

  for (i = 0; i < ARGB_CH_NUM; i++) {
    DMA_Cmd(s_dma_cc[i], DISABLE);
    DMA_SetCurrDataCounter(s_dma_cc[i], STREAM_BUF_WORDS);
  }
  DMA_ClearFlag(ARGB_DMA_CLR_CC);
  for (i = 0; i < ARGB_CH_NUM; i++) {
    DMA_Cmd(s_dma_cc[i], ENABLE);
  }

  s_dbg_kick_push = s_dbg_push;
  s_dbg_min_fifo = (uint16_t)__atomic_load_n(&s_fifo_n, __ATOMIC_RELAXED);
  s_dbg_fill = 0;
  /* 保留 SHORT 等 kick 前已置位的标志 */
  s_dbg_flags = (uint8_t)(s_dbg_flags & DBG_F_SHORT);
  s_dbg_und_mark = ENDMARK_NONE;
  s_dbg_und_filled = 0;
  s_dbg_und_fifo = 0;
  s_dma_on = 1u;
  TIM_Cmd(TIM1, ENABLE);
}

static void stream_finish(void) {
  uint8_t i;
  uint8_t keep = s_stream_en;

  DMA_ITConfig(ARGB_DMA_CC1, DMA_IT_HT | DMA_IT_TC, DISABLE);
  for (i = 0; i < ARGB_CH_NUM; i++) {
    DMA_Cmd(s_dma_cc[i], DISABLE);
    DMA_ITConfig(s_dma_cc[i], DMA_IT_HT | DMA_IT_TC, DISABLE);
  }
  DMA_ClearFlag(ARGB_DMA_CLR_CC);
  argb_stop();

  /* 快照后再清 FIFO，供主循环判断是否「停机时还有存货」 */
  s_dbg_fin_fifo = (uint16_t)__atomic_load_n(&s_fifo_n, __ATOMIC_RELAXED);
  s_dbg_fin_push = s_dbg_push;
  s_dbg_fin_fill = s_dbg_fill;
  if (s_dbg_fin_fifo > 0u) {
    s_dbg_flags = (uint8_t)(s_dbg_flags | DBG_F_LOST);
  }
  if (s_dbg_push > 0u) {
    s_dbg_pending = 1u;
  }

  s_dma_on = 0;
  s_dma_ready = 0;
  s_endmark = ENDMARK_NONE;
  s_fifo_rd = 0;
  s_fifo_wr = 0;
  __atomic_store_n(&s_fifo_n, 0u, __ATOMIC_RELAXED);
  s_prefill_pos = 0;
  s_saw_led = 0;
  s_dbg_push = 0;
  s_dbg_fill = 0;

  if (keep != 0u) {
    /* 跟随仍开：直接重配循环 DMA，下帧 kick 保持轻量 */
    stream_prepare_circular();
  } else {
    TIM_DMACmd(TIM1, ARGB_DMA_CC_ALL, DISABLE);
    TIM_DMACmd(TIM1, TIM_DMA_Update, ENABLE);
    for (i = 0; i < ARGB_CH_NUM; i++) {
      argb_dma_init_ch(s_dma_cc[i], argb_ccr_addr(i));
    }
  }
}

/*
 * half0↔HT，half1↔TC。
 * endmark==none：FIFO 回填；不够 10 灯则余量清 0，endmark=本侧。
 * endmark==异侧：本半区刚发完可写 → 整段填 0，避免停表偏晚环回打出旧 PWM。
 * endmark==本侧：结束段已发完 → 停 DMA。
 *
 * 例：HT 欠载 → 填半区0并 mark=HT；随后 TC 给半区1填0；再 HT 停。
 *     TC 欠载 → 填半区1并 mark=TC；随后 HT 给半区0填0；再 TC 停。
 */
static void stream_on_half_done(uint8_t half) {
  uint8_t mark = (half == 0u) ? ENDMARK_HT : ENDMARK_TC;
  uint16_t filled;
  uint16_t fifo_before;

  if (s_endmark == mark) {
    stream_pad_zero_half(0);
    stream_pad_zero_half(1);
    stream_finish();
    return;
  }

  if (s_endmark != ENDMARK_NONE) {
    stream_pad_zero_half(half);
    return;
  }

  fifo_before = (uint16_t)__atomic_load_n(&s_fifo_n, __ATOMIC_RELAXED);
  filled = stream_fill_half(half);
  {
    uint16_t n_now = (uint16_t)__atomic_load_n(&s_fifo_n, __ATOMIC_RELAXED);
    if (n_now < s_dbg_min_fifo) {
      s_dbg_min_fifo = n_now;
    }
  }
  if (filled < STREAM_LEDS_HALF) {
    s_endmark = mark;
    s_dbg_und_mark = mark;
    s_dbg_und_filled = (uint8_t)filled;
    s_dbg_und_fifo = fifo_before;
    s_dbg_flags = (uint8_t)(s_dbg_flags | DBG_F_UNDER);
  }
}

void argb_stream_start(void) {
  argb_stream_stop();
  s_stream_en = 1u;
  s_dma_on = 0;
  s_endmark = ENDMARK_NONE;
  s_fifo_rd = 0;
  s_fifo_wr = 0;
  __atomic_store_n(&s_fifo_n, 0u, __ATOMIC_RELAXED);
  s_prefill_pos = 0;
  s_saw_led = 0;
  stream_prepare_circular();
  NVIC_SetPriority(DMA1_Channel2_IRQn, (1u << 7));
  NVIC_EnableIRQ(DMA1_Channel2_IRQn);
}

void argb_stream_stop(void) {
  NVIC_DisableIRQ(DMA1_Channel2_IRQn);
  s_stream_en = 0;
  stream_finish();
}

uint8_t argb_stream_is_active(void) { return s_stream_en; }

void argb_stream_push_led(uint8_t b0, uint8_t b1, uint8_t b2) {
  if (s_stream_en == 0u) {
    return;
  }

  s_saw_led = 1u;
  s_dbg_push++;

  /*
   * 开传前：先填满 DMA 环，再往 FIFO 攒 STREAM_START_FIFO 灯才 kick。
   * 开传后：只入 FIFO，由 HT/TC 按存货回填。
   */
  if (s_dma_on == 0u) {
    if (s_prefill_pos < STREAM_BUF_WORDS) {
      argb_encode_byte_to(&s_stream_buf[s_prefill_pos], b0);
      argb_encode_byte_to(&s_stream_buf[s_prefill_pos + 8u], b1);
      argb_encode_byte_to(&s_stream_buf[s_prefill_pos + 16u], b2);
      s_prefill_pos = (uint16_t)(s_prefill_pos + STREAM_LED_WORDS);
      return;
    }

    stream_fifo_put(b0, b1, b2);
    if (__atomic_load_n(&s_fifo_n, __ATOMIC_ACQUIRE) >= STREAM_START_FIFO) {
      s_endmark = ENDMARK_NONE;
      stream_kick_circular();
    }
    return;
  }

  stream_fifo_put(b0, b1, b2);
  {
    uint16_t n_now = (uint16_t)__atomic_load_n(&s_fifo_n, __ATOMIC_RELAXED);
    if (n_now < s_dbg_min_fifo) {
      s_dbg_min_fifo = n_now;
    }
  }
}

void argb_stream_frame_end(void) {
  uint16_t i;

  if (s_stream_en == 0u) {
    return;
  }
  if (s_saw_led == 0u) {
    return;
  }

  /* 未开传的短帧：补 0 后 kick，靠 FIFO 欠载 + endmark 自停 */
  if (s_dma_on == 0u) {
    if ((s_prefill_pos == 0u) &&
        (__atomic_load_n(&s_fifo_n, __ATOMIC_RELAXED) == 0u)) {
      stream_finish();
      return;
    }
    for (i = s_prefill_pos; i < STREAM_BUF_WORDS; i++) {
      s_stream_buf[i] = 0;
    }
    s_prefill_pos = STREAM_BUF_WORDS;
    s_endmark = ENDMARK_NONE;
    s_dbg_flags = (uint8_t)(s_dbg_flags | DBG_F_SHORT);
    stream_kick_circular();
  }
  /* 已在发：后续 HT/TC 排空 FIFO，不够半区则 endmark，同侧再中断停 */
}

void argb_stream_poll_log(void) {
  uint16_t fill, kick, minf, und_fifo, fin_fifo, fin_push;
  uint8_t flags, und_mark, und_filled;
  const char *side;

  if (s_dbg_pending == 0u) {
    return;
  }
  s_dbg_pending = 0;

  fin_push = s_dbg_fin_push;
  fill = s_dbg_fin_fill;
  kick = s_dbg_kick_push;
  minf = s_dbg_min_fifo;
  und_mark = s_dbg_und_mark;
  und_filled = s_dbg_und_filled;
  und_fifo = s_dbg_und_fifo;
  fin_fifo = s_dbg_fin_fifo;
  flags = s_dbg_flags;
  side = (und_mark == ENDMARK_HT) ? "HT" : ((und_mark == ENDMARK_TC) ? "TC" : "-");

  /*
   * push: 本帧 PIOC 推入灯数  fill: HT/TC 从 FIFO 取走
   * kick@: 开传瞬间已 push（环20+FIFO存货）
   * und: 欠载侧 / 该半区取到几灯 / 填之前 fifo_n
   * minfifo: 发送期 FIFO 最低  fin_fifo: 停机时剩余（>0=晚到被清）
   * fl: bit0欠载 bit1停机丢灯 bit2短帧kick bit3 FIFO溢出
   */
  LOGI("argb push=%u fill=%u kick@%u und=%s filled=%u fifo0=%u minfifo=%u fin_fifo=%u fl=0x%02X",
       (unsigned)fin_push, (unsigned)fill, (unsigned)kick, side,
       (unsigned)und_filled, (unsigned)und_fifo, (unsigned)minf,
       (unsigned)fin_fifo, (unsigned)flags);
}

void argb_stream_dma_irq_handler(void) {
  if (DMA_GetITStatus(DMA1_IT_HT2) != RESET) {
    DMA_ClearITPendingBit(DMA1_IT_HT2);
    stream_on_half_done(0);
  }
  if (DMA_GetITStatus(DMA1_IT_TC2) != RESET) {
    DMA_ClearITPendingBit(DMA1_IT_TC2);
    stream_on_half_done(1);
  }
}

static void argb_hsv_to_rgb(uint16_t h, uint8_t s, uint8_t v, uint8_t *r,
                            uint8_t *g, uint8_t *b) {
  uint8_t region, remain, p, q, t;

  if (s == 0) {
    *r = *g = *b = v;
    return;
  }

  h %= 360u;
  region = (uint8_t)(h / 60u);
  remain = (uint8_t)((h - region * 60u) * 255u / 60u);

  p = (uint8_t)((v * (255u - s)) / 255u);
  q = (uint8_t)((v * (255u - (s * remain) / 255u)) / 255u);
  t = (uint8_t)((v * (255u - (s * (255u - remain)) / 255u)) / 255u);

  switch (region) {
  case 0:
    *r = v;
    *g = t;
    *b = p;
    break;
  case 1:
    *r = q;
    *g = v;
    *b = p;
    break;
  case 2:
    *r = p;
    *g = v;
    *b = t;
    break;
  case 3:
    *r = p;
    *g = q;
    *b = v;
    break;
  case 4:
    *r = t;
    *g = p;
    *b = v;
    break;
  default:
    *r = v;
    *g = p;
    *b = q;
    break;
  }
}

void argb_set_pixel(uint8_t ch, uint16_t index, uint8_t r, uint8_t g,
                    uint8_t b) {
  if ((ch >= ARGB_CH_NUM) || (index >= ARGB_LED_NUM)) {
    return;
  }
  s_pixel[ch][index][0] = r;
  s_pixel[ch][index][1] = g;
  s_pixel[ch][index][2] = b;
}

void argb_fill(uint8_t ch, uint8_t r, uint8_t g, uint8_t b) {
  uint16_t i;
  for (i = 0; i < ARGB_LED_NUM; i++) {
    argb_set_pixel(ch, i, r, g, b);
  }
}

void argb_clear(uint8_t ch) { argb_fill(ch, 0, 0, 0); }

void argb_show_rainbow(uint8_t ch, uint16_t hue_offset) {
  uint16_t i;
  uint8_t r, g, b;

  if (ch >= ARGB_CH_NUM) {
    return;
  }

  for (i = 0; i < ARGB_LED_NUM; i++) {
    uint16_t hue = (hue_offset + (i * 360u) / ARGB_LED_NUM) % 360u;
    argb_hsv_to_rgb(hue, 255, 64, &r, &g, &b);
    argb_set_pixel(ch, i, r, g, b);
  }
}

void argb_init(void) {
  GPIO_InitTypeDef GPIO_InitStructure = {0};
  TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure = {0};
  TIM_OCInitTypeDef TIM_OCInitStructure = {0};
  TIM_BDTRInitTypeDef TIM_BDTRInitStructure = {0};
  NVIC_InitTypeDef NVIC_InitStructure = {0};
  uint8_t ch;

  RCC_APB2PeriphClockCmd(
      RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOB | RCC_APB2Periph_TIM1, ENABLE);
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

  GPIO_PinRemapConfig(GPIO_PartialRemap2_TIM1, ENABLE);

  GPIO_ResetBits(GPIOB, GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12);
  GPIO_InitStructure.GPIO_Pin =
      GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_Init(GPIOB, &GPIO_InitStructure);

  TIM_TimeBaseInitStructure.TIM_Period = 10 - 1;
  TIM_TimeBaseInitStructure.TIM_Prescaler =
      (uint16_t)(SystemCoreClock / 8000000u - 1u);
  TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
  TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
  TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
  TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

  TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
  TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
  TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
  TIM_OCInitStructure.TIM_Pulse = 0;
  TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
  TIM_OCInitStructure.TIM_OCNPolarity = TIM_OCNPolarity_High;
  TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;
  TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;

  TIM_OC1Init(TIM1, &TIM_OCInitStructure);
  TIM_OC2Init(TIM1, &TIM_OCInitStructure);
  TIM_OC3Init(TIM1, &TIM_OCInitStructure);
  TIM_OC4Init(TIM1, &TIM_OCInitStructure);

  /* 必须开预装载：跟随用 CC-DMA，关预装载会在周期中途改 CCR→位宽错乱/彩虹乱闪
   */
  TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
  TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
  TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);
  TIM_OC4PreloadConfig(TIM1, TIM_OCPreload_Enable);
  TIM_ARRPreloadConfig(TIM1, ENABLE);

  argb_dma_init_ch(ARGB_DMA_UP, (uint32_t)&TIM1->CH1CVR);
  argb_dma_init_ch(ARGB_DMA_CC1, (uint32_t)&TIM1->CH1CVR);
  argb_dma_init_ch(ARGB_DMA_CC2, (uint32_t)&TIM1->CH2CVR);
  argb_dma_init_ch(ARGB_DMA_CC3, (uint32_t)&TIM1->CH3CVR);
  argb_dma_init_ch(ARGB_DMA_CC4, (uint32_t)&TIM1->CH4CVR);

  TIM_DMACmd(TIM1, TIM_DMA_Update, ENABLE);
  TIM_DMACmd(TIM1, ARGB_DMA_CC_ALL, DISABLE);

  TIM_BDTRInitStructure.TIM_OSSRState = TIM_OSSRState_Enable;
  TIM_BDTRInitStructure.TIM_OSSIState = TIM_OSSIState_Enable;
  TIM_BDTRInitStructure.TIM_LOCKLevel = TIM_LOCKLevel_OFF;
  TIM_BDTRInitStructure.TIM_DeadTime = 0;
  TIM_BDTRInitStructure.TIM_Break = TIM_Break_Disable;
  TIM_BDTRInitStructure.TIM_BreakPolarity = TIM_BreakPolarity_Low;
  TIM_BDTRInitStructure.TIM_AutomaticOutput = TIM_AutomaticOutput_Disable;
  TIM_BDTRConfig(TIM1, &TIM_BDTRInitStructure);

  argb_stop();
  TIM_CtrlPWMOutputs(TIM1, ENABLE);

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
  GPIO_Init(GPIOB, &GPIO_InitStructure);

  NVIC_InitStructure.NVIC_IRQChannel = DMA1_Channel2_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1; /* 低于 PIOC */
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);
  NVIC_DisableIRQ(DMA1_Channel2_IRQn);

  s_stream_en = 0;
  for (ch = 0; ch < ARGB_CH_NUM; ch++) {
    argb_clear(ch);
  }
}

void argb_sync(uint8_t ch) {
  uint16_t count;

  if (ch >= ARGB_CH_NUM) {
    return;
  }
  if (s_stream_en != 0u) {
    return;
  }

  count = argb_encode_bytes(&s_pixel[ch][0][0], ARGB_LED_NUM * 3u);
  argb_send_buf(ch, count);
}

void argb_sync_all(void) {
  uint8_t ch;

  if (s_stream_en != 0u) {
    return;
  }
  for (ch = 0; ch < ARGB_CH_NUM; ch++) {
    argb_sync(ch);
  }
}
