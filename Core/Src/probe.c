#include "probe.h"

#define WINDOW_MAX_MS  20000u          /* toplam 32 bite sığsın (20 s x 84 MHz) */

static volatile probe_result_t acc;
static volatile uint8_t skip;          /* sayaç ortadan başladığı için ilk kenarlar atılır */
static uint8_t  running;
static uint32_t t_start, window;

uint8_t probe_start(uint8_t filter, uint16_t window_ms)
{
  if (running || filter > 15u || window_ms == 0u || window_ms > WINDOW_MAX_MS) return 0;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM5_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_1;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLUP;                /* uç boştaysa sabit 1: hiç kenar gelmez, sonuç n = 0 */
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF2_TIM5;
  HAL_GPIO_Init(GPIOA, &g);

  /* "PWM input" modu: yükselen kenar sayacı CCR2'ye alır (periyot) ve sıfırlar,
     düşen kenar CCR1'e alır (1'de kalma süresi). İkisi de TI2 = PA1'den. */
  TIM5->CR1   = 0;
  TIM5->DIER  = 0;
  TIM5->SMCR  = 0;
  TIM5->CCER  = 0;
  TIM5->PSC   = 0;
  TIM5->ARR   = 0xFFFFFFFFu;
  TIM5->CCMR1 = TIM_CCMR1_CC2S_0 | TIM_CCMR1_CC1S_1 | ((uint32_t)filter << TIM_CCMR1_IC2F_Pos);
  TIM5->CCER  = TIM_CCER_CC2E | TIM_CCER_CC1E | TIM_CCER_CC1P;
  TIM5->SMCR  = TIM_SMCR_TS_2 | TIM_SMCR_TS_1 | TIM_SMCR_SMS_2;    /* tetik TI2FP2, reset modu */
  TIM5->EGR   = TIM_EGR_UG;
  TIM5->SR    = 0;

  acc.n = 0; acc.sum = 0; acc.min = 0xFFFFFFFFu; acc.max = 0; acc.sum_high = 0;
  skip = 2;
  window = window_ms;
  t_start = HAL_GetTick();
  running = 1;

  HAL_NVIC_SetPriority(TIM5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(TIM5_IRQn);
  TIM5->DIER = TIM_DIER_CC2IE;
  TIM5->CR1  = TIM_CR1_CEN;
  return 1;
}

void TIM5_IRQHandler(void)
{
  uint32_t period = TIM5->CCR2, high = TIM5->CCR1;
  TIM5->SR = 0;
  if (skip) { skip--; return; }
  acc.n++;
  acc.sum += period;
  acc.sum_high += high;
  if (period < acc.min) acc.min = period;
  if (period > acc.max) acc.max = period;
}

uint8_t probe_done(probe_result_t *r)
{
  if (!running || HAL_GetTick() - t_start < window) return 0;
  HAL_NVIC_DisableIRQ(TIM5_IRQn);
  TIM5->CR1 = 0;
  TIM5->DIER = 0;
  TIM5->SR = 0;
  HAL_NVIC_ClearPendingIRQ(TIM5_IRQn);
  HAL_GPIO_DeInit(GPIOA, GPIO_PIN_1);
  running = 0;
  r->n = acc.n; r->sum = acc.sum; r->max = acc.max; r->sum_high = acc.sum_high;
  r->min = acc.n ? acc.min : 0u;
  return 1;
}
