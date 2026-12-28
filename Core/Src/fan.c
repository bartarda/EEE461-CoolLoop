#include "fan.h"
#include "tim.h"
#include "micros.h"

/* PWM: TIM4_CH1, PB6 (D10), open-drain. 84 MHz / 3360 = 25 kHz.
   Pin "1" iken serbest bırakılır, hattı fanın kendi pull-up'ı yukarı çeker. */
#define PWM_TOP          3360u        /* TIM4 ARR + 1 */

/* Tach: TIM2_CH3, PB10 (D6), düşen kenar. TIM2 1 MHz sayar, yani zamanlar µs.
   Fan her turda 2 darbe verir. */
#define TACH_TIMEOUT_US  1000000u     /* 1 s darbe yoksa: fan duruyor */
#define TACH_GLITCH_US   5000u        /* bundan sık darbe parazit (> 6000 rpm) */
#define US_PER_MIN       60000000u

static uint16_t duty_pm;              /* binde: 1000 = %100 */

/* Kesmede yazılır, fan_rpm() okur */
static volatile uint32_t t_last, t_prev;   /* son iki darbenin zamanı */
static volatile uint8_t  n_edge;           /* geçerli darbe sayısı (en çok 2) */
static volatile uint32_t rev_us[3];        /* son üç turun süresi */
static volatile uint8_t  n_rev;            /* geçerli tur sayısı (en çok 3) */

void fan_init(void)
{
  /* Tach girişine (PB10, D6) iç pull-up: kablo çıksa bile hat boşta kalıp parazit saymasın */
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_10;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOB, &g);

  fan_set_duty(100);                    /* reset'te hat boştadır, fan tam hızdadır: aynen sürsün */
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_3);
}

void fan_set_duty(uint8_t pct)
{
  fan_set_permille((uint16_t)(pct * 10u));
}

void fan_set_permille(uint16_t pm)
{
  if (pm > 1000) pm = 1000;
  duty_pm = pm;
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, PWM_TOP * pm / 1000u);
}

uint16_t fan_permille(void) { return duty_pm; }

uint8_t fan_duty(void) { return (uint8_t)((duty_pm + 5u) / 10u); }

/* Her tach darbesinde HAL tarafından çağrılır */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM2 || htim->Channel != HAL_TIM_ACTIVE_CHANNEL_3) return;

  uint32_t t = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);

  if (n_edge) {
    uint32_t dt = t - t_last;
    if (dt < TACH_GLITCH_US) return;                    /* parazit: yok say */
    if (dt > TACH_TIMEOUT_US) { n_edge = 0; n_rev = 0; }  /* fan durmuştu: baştan başla */
  }

  if (n_edge == 2) {                                    /* 2 darbe önceye göre = tam 1 tur */
    rev_us[2] = rev_us[1];
    rev_us[1] = rev_us[0];
    rev_us[0] = t - t_prev;
    if (n_rev < 3) n_rev++;
  }
  t_prev = t_last;
  t_last = t;
  if (n_edge < 2) n_edge++;
}

static uint32_t median3(uint32_t a, uint32_t b, uint32_t c)
{
  if (a > b) { uint32_t x = a; a = b; b = x; }
  if (b > c) b = c;
  return a > b ? a : b;
}

uint32_t fan_rpm(void)
{
  __disable_irq();                                      /* değerler okunurken değişmesin */
  uint32_t age = micros() - t_last;
  uint8_t  n   = n_rev;
  uint32_t a = rev_us[0], b = rev_us[1], c = rev_us[2];
  __enable_irq();

  if (n == 0 || age > TACH_TIMEOUT_US) return 0;
  uint32_t us = (n < 3) ? a : median3(a, b, c);
  return (US_PER_MIN + us / 2u) / us;
}

void fan_forget(void)
{
  __disable_irq();
  n_edge = 0; n_rev = 0;
  __enable_irq();
}

uint32_t fan_us_since_pulse(void) { return micros() - t_last; }
