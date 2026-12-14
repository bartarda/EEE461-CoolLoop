#include "temp.h"
#include "adc.h"
#include "tim.h"

#define ADC_BUF_LEN        200u                               /* 100 sample çifti: [LM35, VREFINT] */
#define VREFINT_CAL_VALUE  (*(const uint16_t *)0x1FFF7A2AU)   /* 3.3 V'ta fabrika kalibrasyonu */
#define T_LOW_LIMIT_C      2.0f                               /* altı: sensör kopuk */
#define T_HIGH_LIMIT_C     100.0f                             /* üstü: sensör arızalı */
#define FAULT_TICKS        10u                                /* 10 x 100 ms = 1 s */
#define LPF_K              0.2f                               /* low-pass katsayısı */

static uint16_t adc_buf[ADC_BUF_LEN];
static volatile float   t_raw, t_filt, vdda;
static volatile uint8_t tick_flag, fault;

void temp_start(void)
{
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_BUF_LEN);
  HAL_TIM_Base_Start(&htim3);                                 /* 1 kHz tetik */
}

uint8_t temp_tick_pending(void)
{
  if (!tick_flag) return 0;
  tick_flag = 0;
  return 1;
}

float   temp_raw_c(void)        { return t_raw; }
float   temp_filt_c(void)       { return t_filt; }
float   temp_vdda_mv(void)      { return vdda; }
uint8_t temp_sensor_fault(void) { return fault; }

/* DMA tamponu dolunca (100 ms'de bir) HAL tarafından çağrılır */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1) return;

  HAL_GPIO_TogglePin(DEBUG_PIN_GPIO_Port, DEBUG_PIN_Pin);     /* tick periyodu, osiloskop için */

  uint32_t sum_t = 0, sum_v = 0;
  for (uint32_t i = 0; i < ADC_BUF_LEN; i += 2) {
    sum_t += adc_buf[i];                                      /* Rank 1: LM35 (PA0) */
    sum_v += adc_buf[i + 1];                                  /* Rank 2: VREFINT    */
  }

  float cal = (float)VREFINT_CAL_VALUE;
  vdda  = 3300.0f * cal * (ADC_BUF_LEN / 2) / (float)sum_v;
  t_raw = 330.0f * cal * (float)sum_t / ((float)sum_v * 4095.0f);

  static uint8_t first = 1;
  if (first) { t_filt = t_raw; first = 0; }
  else       { t_filt += LPF_K * (t_raw - t_filt); }

  static uint8_t bad_cnt = 0;
  if (t_raw < T_LOW_LIMIT_C || t_raw > T_HIGH_LIMIT_C) { if (bad_cnt < FAULT_TICKS) bad_cnt++; }
  else bad_cnt = 0;
  fault = (bad_cnt >= FAULT_TICKS);

  tick_flag = 1;
}
