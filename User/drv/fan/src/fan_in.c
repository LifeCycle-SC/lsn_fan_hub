/********************************** (C) COPYRIGHT
 * ******************************* File Name          : fan_in.c Description
 *    : 主板风扇 PWM 捕获 + 4052 转速/积木识别 TIM3_CH1/PA6：PWMI（CCR1 周期 +
 * CCR2 高电平，均来自 TI1） PA7：EXTI 测转速（PWMI 占用 CC2 单元）
 *******************************************************************************/
#include "fan_in.h"
#include "app_config.h"
#include "debug.h"
#include "fan_pwm.h"
#include "log.h"
#include "tick.h"

#define FAN_4052_PORT GPIOC
#define FAN_4052_PIN_S0 GPIO_Pin_15 /* sel0 = ch bit0 */
#define FAN_4052_PIN_S1 GPIO_Pin_14 /* sel1 = ch bit1 */

#define FAN_MB_PWM_PIN GPIO_Pin_6
#define FAN_TACH_PIN GPIO_Pin_7
#define FAN_TACH_EXTI_LINE EXTI_Line7
#define FAN_TACH_PIN_SOURCE GPIO_PinSource7
#define FAN_TACH_PORT_SOURCE GPIO_PortSourceGPIOA

#define FAN_ADC_CHANNEL ADC_Channel_4
#define FAN_ID_SETTLE_US 200u
#define FAN_TACH_SCAN_MS 1000u /* 每通道驻留 1s（tick_ms 非阻塞） */
/* 超时须 > 4 路×驻留，避免轮到别路时把本路转速清掉 */
#define FAN_TACH_TIMEOUT_MS (FAN_TACH_SCAN_MS * FAN_IN_CH_NUM + 1000u)
#define FAN_MB_TIMEOUT_MS 100u
#define FAN_LOG_MS 500u
#define FAN_TACH_PPR 2u
#define FAN_TIM3_HZ 1000000u

/*
 * 上拉 10k + 下拉 10/20/30k → 理想 ADC（满量程 4095）
 * 判定：落在对应中心 ±10% 内；重叠取最近；都不进窗 → 0
 */
#define FAN_ADC_IDEAL_1 2048u /* 10k/10k */
#define FAN_ADC_IDEAL_2 2731u /* 10k/20k */
#define FAN_ADC_IDEAL_3 3072u /* 10k/30k */

static uint8_t s_stack[FAN_IN_CH_NUM];
static uint8_t s_mux;
static volatile uint8_t s_follow_mb = 1u; /* 默认跟主板；hub 模式清 0 */
static volatile uint8_t s_mb_duty;
static volatile uint16_t s_mb_period;
static volatile uint16_t s_mb_high;
static volatile uint16_t s_mb_low;
static volatile uint32_t s_mb_update_ms;

static volatile uint16_t s_rpm[FAN_IN_CH_NUM];
static volatile uint64_t s_tach_last_cyc[FAN_IN_CH_NUM];
static volatile uint32_t s_tach_last_ms[FAN_IN_CH_NUM];
static uint32_t s_scan_ms;
static uint32_t s_log_ms;

static void fan_4052_select(uint8_t ch) {
  /* 硬件：PC15=S0、PC14=S1；旧映射把 bit0/1 对调 → ch1↔ch2 */
  if (ch & 1u) {
    FAN_4052_PORT->BSHR = FAN_4052_PIN_S0;
  } else {
    FAN_4052_PORT->BCR = FAN_4052_PIN_S0;
  }
  if (ch & 2u) {
    FAN_4052_PORT->BSHR = FAN_4052_PIN_S1;
  } else {
    FAN_4052_PORT->BCR = FAN_4052_PIN_S1;
  }
}

static uint16_t fan_adc_read(void) {
  ADC_SoftwareStartConvCmd(ADC1, ENABLE);
  while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET) {
  }
  return ADC_GetConversionValue(ADC1);
}

static uint8_t fan_adc_in_pm10(uint16_t adc, uint16_t ideal) {
  uint16_t lo = (uint16_t)((ideal * 9u) / 10u);
  uint16_t hi = (uint16_t)((ideal * 11u) / 10u);

  return ((adc >= lo) && (adc <= hi)) ? 1u : 0u;
}

static uint8_t fan_adc_to_stack(uint16_t adc) {
  static const uint16_t ideal[3] = {FAN_ADC_IDEAL_1, FAN_ADC_IDEAL_2,
                                    FAN_ADC_IDEAL_3};
  uint8_t best = 0u;
  uint16_t best_err = 0xFFFFu;
  uint8_t i;

  for (i = 0u; i < 3u; i++) {
    if (fan_adc_in_pm10(adc, ideal[i]) != 0u) {
      uint16_t err = (adc > ideal[i]) ? (uint16_t)(adc - ideal[i])
                                      : (uint16_t)(ideal[i] - adc);
      if (err < best_err) {
        best_err = err;
        best = (uint8_t)(i + 1u);
      }
    }
  }
  return best; /* 0=未识别，不输出该口配置 */
}

static void fan_adc_init(void) {
  GPIO_InitTypeDef GPIO_InitStructure = {0};
  ADC_InitTypeDef ADC_InitStructure = {0};

  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  ADC_DeInit(ADC1);
  ADC_CLKConfig(ADC1, ADC_CLK_Div6);
  ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
  ADC_InitStructure.ADC_ScanConvMode = DISABLE;
  ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
  ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
  ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
  ADC_InitStructure.ADC_NbrOfChannel = 1;
  ADC_Init(ADC1, &ADC_InitStructure);

  ADC_RegularChannelConfig(ADC1, FAN_ADC_CHANNEL, 1, ADC_SampleTime_11Cycles);
  ADC_Cmd(ADC1, ENABLE);
}

static void fan_apply_duty(uint8_t duty) {
  uint8_t ch;

  if (s_follow_mb == 0u) {
    return;
  }
  if (duty > 100u) {
    duty = 100u;
  }
  if (duty == s_mb_duty) {
    return;
  }
  s_mb_duty = duty;
  for (ch = 0; ch < FAN_CH_NUM; ch++) {
    fan_pwm_set_duty(ch, duty);
  }
}

void fan_in_set_follow_mb(uint8_t en) {
  s_follow_mb = (en != 0u) ? 1u : 0u;
  s_mb_duty = 0xFFu; /* 强制下次跟随时重刷占空比 */
}

static void fan_tim3_pwmi_init(void) {
  GPIO_InitTypeDef GPIO_InitStructure = {0};
  TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure = {0};
  TIM_ICInitTypeDef TIM_ICInitStructure = {0};
  NVIC_InitTypeDef NVIC_InitStructure = {0};
  uint16_t psc;

  RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOA, ENABLE);
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

  GPIO_PinRemapConfig(GPIO_PartialRemap2_TIM3, DISABLE);
  GPIO_PinRemapConfig(GPIO_PartialRemap1_TIM3, DISABLE);
  GPIO_PinRemapConfig(GPIO_FullRemap_TIM3, DISABLE);

  GPIO_InitStructure.GPIO_Pin = FAN_MB_PWM_PIN;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  psc = (uint16_t)(SystemCoreClock / FAN_TIM3_HZ);
  if (psc > 0u) {
    psc = (uint16_t)(psc - 1u);
  }

  TIM_TimeBaseInitStructure.TIM_Period = 0xFFFFu;
  TIM_TimeBaseInitStructure.TIM_Prescaler = psc;
  TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
  TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
  TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
  TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);

  /*
   * PWMI：上升沿复位 CNT
   *   CCR1 = 周期（升→升）
   *   CCR2 = 高电平宽（升→降，TI1 间接）
   */
  TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
  TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
  TIM_ICInitStructure.TIM_ICFilter = 0x04;
  TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;
  TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
  TIM_PWMIConfig(TIM3, &TIM_ICInitStructure);

  TIM_SelectInputTrigger(TIM3, TIM_TS_TI1FP1);
  TIM_SelectSlaveMode(TIM3, TIM_SlaveMode_Reset);
  TIM_SelectMasterSlaveMode(TIM3, TIM_MasterSlaveMode_Enable);

  NVIC_InitStructure.NVIC_IRQChannel = TIM3_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);

  TIM_ITConfig(TIM3, TIM_IT_CC1, ENABLE);
  TIM_Cmd(TIM3, ENABLE);
}

static void fan_tach_exti_init(void) {
  GPIO_InitTypeDef GPIO_InitStructure = {0};
  EXTI_InitTypeDef EXTI_InitStructure = {0};
  NVIC_InitTypeDef NVIC_InitStructure = {0};

  RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOA, ENABLE);

  /* 外部已有限流/上拉，内部上拉会使分压异常 → 浮空 */
  GPIO_InitStructure.GPIO_Pin = FAN_TACH_PIN;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  GPIO_EXTILineConfig(FAN_TACH_PORT_SOURCE, FAN_TACH_PIN_SOURCE);
  EXTI_InitStructure.EXTI_Line = FAN_TACH_EXTI_LINE;
  EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
  EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
  EXTI_InitStructure.EXTI_LineCmd = ENABLE;
  EXTI_Init(&EXTI_InitStructure);

  NVIC_InitStructure.NVIC_IRQChannel = EXTI7_0_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);
}

void fan_in_init(void) {
  GPIO_InitTypeDef GPIO_InitStructure = {0};
  uint8_t i;

  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOA, ENABLE);

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  GPIO_InitStructure.GPIO_Pin = FAN_4052_PIN_S0 | FAN_4052_PIN_S1;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_Init(FAN_4052_PORT, &GPIO_InitStructure);

  for (i = 0; i < FAN_IN_CH_NUM; i++) {
    s_stack[i] = 0;
    s_rpm[i] = 0;
    s_tach_last_cyc[i] = 0;
    s_tach_last_ms[i] = 0;
  }
  s_mux = 0;
  s_mb_duty = 0xFFu;
  s_mb_period = 0;
  s_mb_high = 0;
  s_mb_low = 0;
  s_mb_update_ms = 0;
  s_scan_ms = 0;
  s_log_ms = 0;

  fan_4052_select(0);
  fan_adc_init();
  fan_tim3_pwmi_init();
  fan_tach_exti_init();
  /* 不在此处 fan_apply_duty：须等 fan_pwm_init，且积木检测要在 TIM 推挽之前 */
}

void fan_in_lock_model(void) {
  GPIO_InitTypeDef GPIO_InitStructure = {0};
  uint8_t ch;

  /*
   * 积木下拉在 ARGB 线（经 4052→PA4，板上 10k 上拉）。
   * 必须在 TIM1/TIM2 配成推挽之前：脚浮空，分压才有效。
   * TIM2：复位后/显式 IN_FLOATING 即为高阻，支持；一旦 AF_PP 则不能再测。
   */
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

  GPIO_InitStructure.GPIO_Pin =
      GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  GPIO_InitStructure.GPIO_Pin =
      GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12;
  GPIO_Init(GPIOB, &GPIO_InitStructure);

  Delay_Us(FAN_ID_SETTLE_US);

  /* 上电只扫一轮：10k/20k/30k 下拉 → 1/2/3 把，不考虑热插拔 */
  for (ch = 0; ch < FAN_IN_CH_NUM; ch++) {
    uint16_t adc;

    /* 临时：PB0 在测量窗内拉高，示波器可对 PA4/ARGB 电压对齐 */
    STATUS_LED_PORT->BSHR = STATUS_LED_PIN;

    fan_4052_select(ch);
    Delay_Us(FAN_ID_SETTLE_US);
    adc = fan_adc_read();
    s_stack[ch] = fan_adc_to_stack(adc);

    Delay_Ms(2); /* 拉长记号边沿，方便抓波形 */
    STATUS_LED_PORT->BCR = STATUS_LED_PIN;
    Delay_Ms(2);

    LOGD("fan%u id_adc=%u stack=%u", ch, adc, s_stack[ch]);
  }
  fan_4052_select(s_mux);
  Delay_Us(FAN_ID_SETTLE_US);
}

void fan_in_tim3_irq_handler(void) {
  if (TIM_GetITStatus(TIM3, TIM_IT_CC1) != RESET) {
    uint16_t period = TIM_GetCapture1(TIM3);
    uint16_t high = TIM_GetCapture2(TIM3);

    TIM_ClearITPendingBit(TIM3, TIM_IT_CC1);

    /*
     * 1MHz 计数：25kHz→40，12.5kHz→80。
     * pulse(高) 必须 < period。
     */
    if ((period >= 20u) && (period <= 100u) && (high < period)) {
      uint16_t low = (uint16_t)(period - high);
      uint8_t duty_high;

      s_mb_period = period;
      s_mb_high = high;
      s_mb_low = low;
      s_mb_update_ms = tick_ms();

      /* 信号源 0~100 与 high% 一致，输出跟随高电平占空比 */
      duty_high = (uint8_t)(((uint32_t)high * 100u + (period / 2u)) / period);
      fan_apply_duty(duty_high);
    }
  }
}

void fan_in_tach_exti_irq_handler(void) {
  if (EXTI_GetITStatus(FAN_TACH_EXTI_LINE) != RESET) {
    uint8_t ch = s_mux;
    uint64_t now = Delay_GetCycles();
    uint64_t last = s_tach_last_cyc[ch];

    EXTI_ClearITPendingBit(FAN_TACH_EXTI_LINE);

    if (last != 0u) {
      uint64_t dt = now - last;
      if (dt > (SystemCoreClock / 1000u)) {
        uint32_t rpm = (uint32_t)((60ull * (uint64_t)SystemCoreClock) /
                                  (dt * (uint64_t)FAN_TACH_PPR));
        if (rpm > 20000u) {
          rpm = 0;
        }
        s_rpm[ch] = (uint16_t)rpm;
      }
    }
    s_tach_last_cyc[ch] = now;
    s_tach_last_ms[ch] = tick_ms();
  }
}

void fan_in_process(void) {
  uint32_t now = tick_ms();
  uint8_t ch;

  if ((s_mb_update_ms != 0u) &&
      ((uint32_t)(now - s_mb_update_ms) > FAN_MB_TIMEOUT_MS)) {
    /* 无边沿：按 PA6 电平当作 0%/100% 直流 */
    fan_apply_duty((GPIOA->INDR & FAN_MB_PWM_PIN) ? 100u : 0u);
    s_mb_period = 0;
    s_mb_high = 0;
    s_mb_low = 0;
    s_mb_update_ms = 0;
  }

  for (ch = 0; ch < FAN_IN_CH_NUM; ch++) {
    if ((s_tach_last_ms[ch] != 0u) &&
        ((uint32_t)(now - s_tach_last_ms[ch]) > FAN_TACH_TIMEOUT_MS)) {
      s_rpm[ch] = 0;
      s_tach_last_cyc[ch] = 0;
      s_tach_last_ms[ch] = 0;
    }
  }

  if ((uint32_t)(now - s_scan_ms) >= FAN_TACH_SCAN_MS) {
    s_scan_ms = now;
    s_mux = (uint8_t)((s_mux + 1u) % FAN_IN_CH_NUM);
    fan_4052_select(s_mux);
    s_tach_last_cyc[s_mux] = 0;
  }

  if ((uint32_t)(now - s_log_ms) >= FAN_LOG_MS) {
    uint16_t period;
    uint16_t high;
    uint16_t low;
    uint8_t out_duty;
    uint8_t duty_high;
    uint8_t duty_low;

    s_log_ms = now;

    __disable_irq();
    period = s_mb_period;
    high = s_mb_high;
    low = s_mb_low;
    out_duty = (s_mb_duty > 100u) ? 0u : s_mb_duty;
    __enable_irq();

    if (period != 0u) {
      duty_high = (uint8_t)(((uint32_t)high * 100u + (period / 2u)) / period);
      duty_low = (uint8_t)(((uint32_t)low * 100u + (period / 2u)) / period);
    } else {
      duty_high = 0;
      duty_low = 0;
    }

    LOGI("fan pwm low=%u%% high=%u%% period=%u high=%u low=%u out=%u", duty_low,
         duty_high, period, high, low, out_duty);

    LOGD("fan rpm ch0=%u ch1=%u ch2=%u ch3=%u mux=%u", s_rpm[0], s_rpm[1],
         s_rpm[2], s_rpm[3], s_mux);
  }
}

uint8_t fan_in_get_mb_duty(void) { return (s_mb_duty > 100u) ? 0u : s_mb_duty; }

uint8_t fan_in_get_stack(uint8_t ch) {
  if (ch >= FAN_IN_CH_NUM) {
    return 0;
  }
  return s_stack[ch];
}

uint16_t fan_in_get_rpm(uint8_t ch) {
  if (ch >= FAN_IN_CH_NUM) {
    return 0;
  }
  return s_rpm[ch];
}
