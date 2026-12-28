#include "temp.h"
#include "adc.h"
#include "tim.h"
#include "micros.h"

/* ---- Sensör ayarları ----
   LM35: 10 mV/°C, 0 °C'de 0 mV.  Yedek TMP36 (aynı bacaklar, 3V3 beslenir): 0 °C'de 500 mV. */
#define SENSOR_ZERO_MV     0.0f        /* LM35: 0, TMP36: 500 */
#define T_OFFSET_C         0.0f        /* tek nokta kalibrasyonu: T-2 testinin önerdiği değer */

#define T_LOW_LIMIT_C      5.0f        /* kopuk hatta 1.5 °C okundu, 5'in altı arıza */
#define T_HIGH_LIMIT_C     100.0f
#define FAULT_TICKS        10u         /* 1 s boyunca sınır dışı */
#define LPF_K              0.2f        /* alçak geçiren süzgeç katsayısı */

/* DMA tamponu: [LM35, VREFINT] x 100. TIM3 her 1 ms'de bir çift ölçtürür, 100 ms'de dolar. */
#define N_SAMPLES          100u
#define ADC_BUF_LEN        (2u * N_SAMPLES)
#ifndef VREFINT_CAL_VALUE
#define VREFINT_CAL_VALUE  (*(const uint16_t *)0x1FFF7A2AU)   /* fabrikada 3.3 V'ta ölçülmüş değer */
#endif

/* İç sensörün fabrika kalibrasyonu: 30 °C ve 110 °C'de, 3.3 V'ta okunan değerler */
#ifndef TS_CAL1_VALUE
#define TS_CAL1_VALUE      (*(const uint16_t *)0x1FFF7A2CU)
#define TS_CAL2_VALUE      (*(const uint16_t *)0x1FFF7A2EU)
#endif
#define CHIP_CHANNEL       18u
#define CHIP_LPF_K         0.05f       /* 2 s: tek ölçüm adımı 0.3 °C */
#define OFFSET_DEFAULT_C   (-6.0f)     /* LM35 hiç görülmediyse: çip ortamdan bu kadar sıcak varsayılır */
#define OFFSET_READY       100u        /* 10 s birlikte ölçünce fark güvenilir */
#define OFFSET_MEMORY      200u        /* farkın zaman sabiti 20 s */

static uint16_t adc_buf[ADC_BUF_LEN];

/* Kesmede yazılır */
static volatile float    t_raw, t_filt, vdda;
static volatile uint8_t  fault;
static volatile uint32_t ticks;
static volatile float    chip;                          /* çip sıcaklığı, süzülmüş */
static volatile float    offset = OFFSET_DEFAULT_C;     /* LM35 - çip */
static volatile uint32_t n_offset;                      /* farkın öğrenildiği tick sayısı */
static uint8_t           chip_valid;
static temp_stats_t      st;
static volatile uint32_t st_n;         /* istatistikteki tick sayısı */
static float             st_mv_sum, st_t_min, st_t_max;

/* Ana döngü */
static uint32_t handled, missed;

/* 4 ölçümlük "injected" grup: TIM3'ün başlattığı LM35 ölçümlerinin arasına girer, onları bozmaz */
static void chip_setup(void)
{
  ADC1_COMMON->CCR |= ADC_CCR_TSVREFE;
  ADC1->SMPR1 |= ADC_SMPR1_SMP18;                       /* 480 çevrim = 23 µs (en az 10 µs gerekir) */
  ADC1->JSQR = (3u << ADC_JSQR_JL_Pos) | CHIP_CHANNEL | CHIP_CHANNEL << 5 | CHIP_CHANNEL << 10 | CHIP_CHANNEL << 15;
}

static void chip_measure(float v)                       /* öncekini oku, yenisini başlat */
{
  if (ADC1->SR & ADC_SR_JEOC) {
    ADC1->SR = ~ADC_SR_JEOC;
    float raw = (float)(ADC1->JDR1 + ADC1->JDR2 + ADC1->JDR3 + ADC1->JDR4) * 0.25f * v / 3300.0f;
    float t = 30.0f + 80.0f * (raw - (float)TS_CAL1_VALUE) / (float)(TS_CAL2_VALUE - TS_CAL1_VALUE);
    if (chip_valid) chip += CHIP_LPF_K * (t - chip);
    else            { chip = t; chip_valid = 1; }
  }
  ADC1->CR2 |= ADC_CR2_JSWSTART;
}

/* LM35 sağlamken aradaki farkı öğren: önce düz ortalama, sonra 20 s'lik süzgeç */
static void learn_offset(float t)
{
  if (n_offset < OFFSET_MEMORY) n_offset++;
  offset += (t - chip - offset) / (float)n_offset;
}

void temp_start(void)
{
  chip_setup();
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_BUF_LEN);
  HAL_TIM_Base_Start(&htim3);
}

uint8_t temp_tick_pending(void)
{
  uint32_t t = ticks;
  if (t == handled) return 0;
  missed += t - handled - 1u;          /* döngü geciktiyse aradaki tick'ler kaçtı */
  handled = t;
  return 1;
}

float    temp_raw_c(void)        { return t_raw; }
float    temp_filt_c(void)       { return t_filt; }
float    temp_vdda_mv(void)      { return vdda; }
uint8_t  temp_sensor_fault(void) { return fault; }
uint32_t temp_ticks(void)        { return ticks; }
uint32_t temp_missed(void)       { return missed; }
float    temp_chip_c(void)       { return chip; }
float    temp_backup_c(void)     { return chip + offset; }
uint8_t  temp_backup_ready(void) { return n_offset >= OFFSET_READY; }

/* Tampon dolunca (100 ms) DMA kesmesinden çağrılır: kontrol tick'i budur */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1) return;

  static uint32_t t_prev;
  uint32_t now = micros();
  HAL_GPIO_TogglePin(DEBUG_PIN_GPIO_Port, DEBUG_PIN_Pin);     /* D4: ölçüm işareti */

  uint32_t sum_t = 0, sum_v = 0;
  uint16_t lo = 0xFFFF, hi = 0;
  for (uint32_t i = 0; i < ADC_BUF_LEN; i += 2) {
    uint16_t x = adc_buf[i];
    sum_t += x;
    sum_v += adc_buf[i + 1];
    if (x < lo) lo = x;
    if (x > hi) hi = x;
  }

  /* VREFINT besleme gerilimini verir, LM35'in gerilimi buna göre hesaplanır */
  float v  = 3300.0f * (float)VREFINT_CAL_VALUE * (float)N_SAMPLES / (float)sum_v;
  float mv = v * (float)sum_t / ((float)N_SAMPLES * 4095.0f);
  float t  = (mv - SENSOR_ZERO_MV) / 10.0f + T_OFFSET_C;
  vdda  = v;
  t_raw = t;
  if (ticks == 0) t_filt = t;
  else            t_filt += LPF_K * (t - t_filt);

  static uint8_t bad_cnt = 0;
  if (t < T_LOW_LIMIT_C || t > T_HIGH_LIMIT_C) { if (bad_cnt < FAULT_TICKS) bad_cnt++; }
  else bad_cnt = 0;
  fault = (bad_cnt >= FAULT_TICKS);

  chip_measure(v);
  float jump = t - t_filt;                                /* kopma anındaki değerler farkı bozmasın */
  if (chip_valid && bad_cnt == 0 && jump < 2.0f && jump > -2.0f) learn_offset(t);

  /* Tanı: periyot, gürültü */
  float ripple = v * (float)(hi - lo) / 4095.0f;
  if (st_n == 0) {
    st.period_min = 0xFFFFFFFFu; st.period_max = 0;
    st.ripple_mv = 0; st_mv_sum = 0; st_t_min = t; st_t_max = t;
  }
  if (ticks > 0) {
    uint32_t p = now - t_prev;
    if (p < st.period_min) st.period_min = p;
    if (p > st.period_max) st.period_max = p;
  }
  if (ripple > st.ripple_mv) st.ripple_mv = ripple;
  if (t < st_t_min) st_t_min = t;
  if (t > st_t_max) st_t_max = t;
  st_mv_sum += mv;
  st_n++;

  t_prev = now;
  ticks++;
}

void temp_stats(temp_stats_t *s)
{
  __disable_irq();                     /* okurken yeni tick değiştirmesin */
  *s = st;
  uint32_t n = st_n;
  float sum = st_mv_sum, a = st_t_min, b = st_t_max;
  st_n = 0;
  __enable_irq();

  if (n == 0 || s->period_max == 0) { s->period_min = 0; s->period_max = 0; }
  s->input_mv = n ? sum / (float)n : 0.0f;
  s->spread_c = n ? b - a : 0.0f;
}
