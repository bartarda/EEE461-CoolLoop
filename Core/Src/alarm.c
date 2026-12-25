#include "alarm.h"
#include "fsm.h"                      /* FAULT_* bitleri */
#include "tim.h"

#define BUZ_ON_CCR  500               /* TIM3 CH2 %50 duty = 1 kHz ton */
#define TASK_MS     50
#define BEEP_MS     200               /* alarm desenindeki öten kısım */
#define PERIOD_SLOW 1000              /* SENS / FAN */
#define PERIOD_FAST 400               /* OVT */

static uint8_t  cur_faults;           /* şu anki arıza bitleri */
static uint8_t  muted_faults;         /* susturulmuş arızalar */
static uint16_t click_ms;             /* kalan tık süresi */
static uint16_t phase_ms;             /* desen içindeki konum */

static void buzzer(uint8_t on)
{
  /* Susturmak için duty = 0. HAL_TIM_PWM_Stop KULLANMA: TIM3'ü (ADC tetiği) durdurur */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, on ? BUZ_ON_CCR : 0);
}

void alarm_init(void)
{
  cur_faults = 0; muted_faults = 0; click_ms = 0; phase_ms = 0;
  buzzer(0);
}

void alarm_click(void)
{
  click_ms = TASK_MS;
}

void alarm_set(uint8_t faults)
{
  if (faults & (uint8_t)~cur_faults) phase_ms = 0;   /* yeni arıza: desen baştan */
  muted_faults &= faults;                            /* kalkan arızanın susturması da kalkar */
  cur_faults = faults;
}

void alarm_mute(void)
{
  muted_faults = cur_faults;
}

uint8_t alarm_is_active(void)
{
  return (cur_faults & (uint8_t)~muted_faults) != 0;
}

void alarm_task(void)
{
  uint8_t on = 0;
  uint8_t active = cur_faults & (uint8_t)~muted_faults;

  if (active) {
    uint16_t period = (active & FAULT_OVERTEMP) ? PERIOD_FAST : PERIOD_SLOW;
    on = (phase_ms < BEEP_MS);
    phase_ms += TASK_MS;
    if (phase_ms >= period) phase_ms = 0;
  } else {
    phase_ms = 0;
  }

  if (click_ms) {                                    /* tık, alarmın üstüne biner */
    on = 1;
    click_ms = (click_ms > TASK_MS) ? (uint16_t)(click_ms - TASK_MS) : 0;
  }
  buzzer(on);
}
