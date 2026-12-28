#include "fsm.h"
#include "curve.h"

/* ---- Ayarlar (proposal FR-6, FR-8, FR-10) ---- */
#define T_ON_DEFAULT_X2   60        /* 0.5 °C birimi: 30.0 °C */
#define T_ON_MIN_X2       50        /* 25.0 °C */
#define T_ON_MAX_X2       80        /* 40.0 °C */
#define STANDBY_HYST_C    2.0f      /* AUTO → STANDBY: T < T_on − 2 °C */
#define T_OVERTEMP_C      60.0f     /* aşırı sıcaklık: FAULT */
#define T_OVERTEMP_CLR_C  58.0f     /* bunun altında kalkar */
#define RPM_MIN           500
#define RPM_MAX           1700
#define RPM_PER_C         80        /* n* = 500 + 80·(T − T_on) */
#define RPM_FULL          2100      /* açılış testi ve FAULT: tam hız */
#define MANUAL_STEP       50        /* encoder çentiği başına rpm */
#define MANUAL_DEFAULT    1000
#define INIT_TICKS        30        /* 3 s: fan tam hızda denenir, sıcaklık süzgeci oturur */

static fsm_state_t state;           /* 0 = ST_INIT */
static uint8_t     faults;
static int         t_on_x2 = T_ON_DEFAULT_X2;
static int         manual_rpm = MANUAL_DEFAULT;
static int         target_rpm;
static uint8_t     init_cnt;
static float       t_last;          /* son sıcaklık: buton ve encoder da hedefi hemen günceller */

static uint8_t     back_manual;     /* öğrenme bitince MANUAL'a dön */

static const char *const names[] = { "INIT", "AUTO", "MANUAL", "STANDBY", "FAULT", "LEARN" };

static int clamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static float t_on_c(void) { return (float)t_on_x2 * 0.5f; }

static int fan_curve(float t)
{
  float n = RPM_MIN + RPM_PER_C * (t - t_on_c());
  if (n < RPM_MIN) n = RPM_MIN;
  if (n > RPM_MAX) n = RPM_MAX;
  return (int)(n + 0.5f);
}

/* Takılı fan 500-1700 rpm'in tamamına çıkamıyorsa hedefi onun aralığında tut */
static int reachable(int n)
{
  int lo = curve_rpm_min() * 11 / 10, hi = curve_rpm_max() * 95 / 100;
  if (hi < lo) hi = lo;
  return clamp(n, lo, hi);
}

static void update_target(void)
{
  switch (state) {
    case ST_AUTO:    target_rpm = reachable(fan_curve(t_last)); break;
    case ST_MANUAL:  target_rpm = reachable(manual_rpm);        break;
    case ST_STANDBY:                                            /* fan kapalı */
    case ST_LEARN:   target_rpm = 0;                            break;
    default:         target_rpm = RPM_FULL;                     break;   /* INIT, FAULT */
  }
}

void fsm_init(void)
{
  state = ST_INIT; faults = 0; init_cnt = 0;
  update_target();
}

void fsm_step(float t, uint8_t sensor_fault, uint8_t fan_fault)
{
  t_last = t;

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
    case ST_INIT:                   /* fan dönmezse control.c 2.5 s'de arıza verir, buraya gelinmez */
      if (++init_cnt >= INIT_TICKS) state = (t >= t_on_c()) ? ST_AUTO : ST_STANDBY;
      break;
    case ST_AUTO:
      if (t < t_on_c() - STANDBY_HYST_C) state = ST_STANDBY;
      break;
    case ST_STANDBY:
      if (t >= t_on_c()) state = ST_AUTO;
      break;
    case ST_MANUAL:
    case ST_LEARN:
      break;
    case ST_FAULT:
      if (!faults) state = ST_AUTO;
      break;
  }

  /* 3) Hedef hız */
  update_target();
}

void fsm_button(void)
{
  if (state == ST_AUTO || state == ST_STANDBY) {
    manual_rpm = (target_rpm > 0) ? clamp((target_rpm + 25) / 50 * 50, RPM_MIN, RPM_MAX)
                                  : MANUAL_DEFAULT;
    state = ST_MANUAL;
  } else if (state == ST_MANUAL) {
    state = (t_last < t_on_c() - STANDBY_HYST_C) ? ST_STANDBY : ST_AUTO;
  }
  /* INIT, FAULT ve LEARN'de buton etkisiz */
  update_target();
}

void fsm_encoder(int delta)
{
  if (state == ST_MANUAL)
    manual_rpm = clamp(manual_rpm + delta * MANUAL_STEP, RPM_MIN, RPM_MAX);
  else if (state == ST_AUTO || state == ST_STANDBY)
    t_on_x2 = clamp(t_on_x2 + delta, T_ON_MIN_X2, T_ON_MAX_X2);    /* çentik başına 0.5 °C */
  update_target();
}

uint8_t fsm_set_manual(uint8_t on)
{
  if (state == ST_INIT || state == ST_FAULT || state == ST_LEARN) return 0;
  if ((state == ST_MANUAL) != (on != 0)) fsm_button();
  return 1;
}

uint8_t fsm_set_rpm(int rpm)
{
  if (rpm < RPM_MIN || rpm > RPM_MAX) return 0;
  manual_rpm = rpm;
  return 1;
}

uint8_t fsm_set_t_on_x2(int v)
{
  if (v < T_ON_MIN_X2 || v > T_ON_MAX_X2) return 0;
  t_on_x2 = v;
  return 1;
}

uint8_t fsm_learn(uint8_t on)
{
  if (on) {
    if (state == ST_INIT || state == ST_FAULT || state == ST_LEARN) return 0;
    back_manual = (state == ST_MANUAL);
    state = ST_LEARN;
  } else if (state == ST_LEARN) {
    state = back_manual ? ST_MANUAL : ST_AUTO;       /* soğuksa AUTO bir sonraki tick'te STANDBY olur */
  }
  update_target();
  return 1;
}

fsm_state_t fsm_state(void)      { return state; }
const char *fsm_state_name(void) { return names[state]; }
uint8_t     fsm_faults(void)     { return faults; }
int         fsm_target_rpm(void) { return target_rpm; }
uint8_t     fsm_full_speed(void) { return state == ST_INIT || state == ST_FAULT; }
int         fsm_t_on_x2(void)    { return t_on_x2; }
int         fsm_manual_rpm(void) { return manual_rpm; }
