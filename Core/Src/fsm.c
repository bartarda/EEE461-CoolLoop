#include "fsm.h"

/* ---- Ayarlar (tasarım özeti) ---- */
#define T_ON_DEFAULT      30        /* °C, encoder ile 25–40 */
#define T_ON_MIN          25
#define T_ON_MAX          40
#define STANDBY_HYST_C    1.0f      /* AUTO → STANDBY: T < T_on − 1 °C */
#define T_OVERTEMP_C      60.0f     /* aşırı sıcaklık: FAULT */
#define T_OVERTEMP_CLR_C  58.0f     /* bunun altında kalkar */
#define RPM_MIN           500
#define RPM_MAX           1700
#define RPM_PER_C         80        /* n* = 500 + 80·(T − T_on) */
#define RPM_FULL          2100      /* FAULT'ta tam hız */
#define MANUAL_STEP       50        /* encoder çentiği başına rpm */
#define MANUAL_DEFAULT    1000
#define INIT_TICKS        10        /* 1 s: filtre otursun */

static fsm_state_t state;           /* 0 = ST_INIT */
static uint8_t     faults;
static int         t_on = T_ON_DEFAULT;
static int         manual_rpm = MANUAL_DEFAULT;
static int         target_rpm;
static uint8_t     init_cnt;

static const char *const names[] = { "INIT", "AUTO", "MANUAL", "STANDBY", "FAULT" };

static int clamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static int fan_curve(float t)
{
  float n = RPM_MIN + RPM_PER_C * (t - (float)t_on);
  if (n < RPM_MIN) n = RPM_MIN;
  if (n > RPM_MAX) n = RPM_MAX;
  return (int)(n + 0.5f);
}

void fsm_init(void)
{
  state = ST_INIT; faults = 0; target_rpm = 0; init_cnt = 0;
}

void fsm_step(float t, uint8_t sensor_fault, uint8_t fan_fault)
{
  /* 1) Arıza bayrakları */
  if (sensor_fault) faults |= FAULT_SENSOR;
  else              faults &= (uint8_t)~FAULT_SENSOR;

  if (t >= T_OVERTEMP_C)          faults |= FAULT_OVERTEMP;
  else if (t <= T_OVERTEMP_CLR_C) faults &= (uint8_t)~FAULT_OVERTEMP;   /* 58–60 arası: önceki hâl korunur */

  if (fan_fault) faults |= FAULT_FAN;
  else           faults &= (uint8_t)~FAULT_FAN;

  /* 2) Geçişler */
  if (faults) state = ST_FAULT;

  switch (state) {
    case ST_INIT:
      if (++init_cnt >= INIT_TICKS) state = (t >= (float)t_on) ? ST_AUTO : ST_STANDBY;
      break;
    case ST_AUTO:
      if (t < (float)t_on - STANDBY_HYST_C) state = ST_STANDBY;
      break;
    case ST_STANDBY:
      if (t >= (float)t_on) state = ST_AUTO;
      break;
    case ST_MANUAL:
      break;
    case ST_FAULT:
      if (!faults) state = ST_AUTO;
      break;
  }

  /* 3) Hedef hız */
  switch (state) {
    case ST_AUTO:   target_rpm = fan_curve(t); break;
    case ST_MANUAL: target_rpm = manual_rpm;   break;
    case ST_FAULT:  target_rpm = RPM_FULL;     break;
    default:        target_rpm = 0;            break;   /* INIT, STANDBY: fan kapalı */
  }
}

void fsm_button(void)
{
  if (state == ST_AUTO || state == ST_STANDBY) {
    manual_rpm = (target_rpm > 0) ? clamp((target_rpm + 25) / 50 * 50, RPM_MIN, RPM_MAX)
                                  : MANUAL_DEFAULT;
    state = ST_MANUAL;
  } else if (state == ST_MANUAL) {
    state = ST_AUTO;                /* soğuksa bir sonraki tick'te STANDBY'a geçer */
  }
  /* INIT ve FAULT'ta buton etkisiz */
}

void fsm_encoder(int delta)
{
  if (state == ST_MANUAL)
    manual_rpm = clamp(manual_rpm + delta * MANUAL_STEP, RPM_MIN, RPM_MAX);
  else if (state == ST_AUTO || state == ST_STANDBY)
    t_on = clamp(t_on + delta, T_ON_MIN, T_ON_MAX);
}

uint8_t fsm_set_manual(uint8_t on)
{
  if (state == ST_INIT || state == ST_FAULT) return 0;
  if ((state == ST_MANUAL) != (on != 0)) fsm_button();
  return 1;
}

uint8_t fsm_set_rpm(int rpm)
{
  if (rpm < RPM_MIN || rpm > RPM_MAX) return 0;
  manual_rpm = rpm;
  return 1;
}

uint8_t fsm_set_t_on(int t_c)
{
  if (t_c < T_ON_MIN || t_c > T_ON_MAX) return 0;
  t_on = t_c;
  return 1;
}

fsm_state_t fsm_state(void)      { return state; }
const char *fsm_state_name(void) { return names[state]; }
uint8_t     fsm_faults(void)     { return faults; }
int         fsm_target_rpm(void) { return target_rpm; }
int         fsm_t_on(void)       { return t_on; }
int         fsm_manual_rpm(void) { return manual_rpm; }
