#include "diag.h"
#include "curve.h"
#include "fan.h"
#include "fsm.h"
#include "power.h"

/* Süreler kontrol tick'i (100 ms) cinsinden */
#define SUPPLY_MIN_MV   9000.0f
#define SUPPLY_TICKS    5u
#define NO_CURRENT_MA   1.5f           /* fan takılıysa dururken bile birkaç mA çeker */
#define NO_CURRENT_TICKS 10u
#define PULSE_MA        10.0f          /* sıkışmış fan arada bir kalkmayı dener */
#define RUN_MA_DEFAULT  80.0f          /* %100 duty'deki akım öğrenilmediyse */
#define RUN_TICKS       20u            /* 2 s boyunca kesintisiz: fan dönüyor */
#define JAM_TICKS       40u

#define AIR_LPF         0.1f           /* 1 s'lik süzgeç */
#define AIR_STEADY      20u
#define AIR_SET         30u            /* sınır 3 s aşılınca uyar */
#define AIR_CLEAR       20u
#define AIR_CLEAR_PART  0.7f           /* sapma sınırın %70'inin altına inince kalkar */
#define AIR_MIN_MA      3.0f           /* küçük akımlarda ölçüm hatası büyük: en az bu kadar fark */

static diag_t    code;
static uint8_t   t_supply;
static airflow_t air;

static float absf(float v) { return v < 0.0f ? -v : v; }
static void  count(uint8_t *n, uint8_t yes) { if (!yes) *n = 0; else if (*n < 255u) (*n)++; }

/* FAN arızası varken nedeni: FAULT'ta duty %100'dür, akım buna göre değerlendirilir */
static diag_t fan_cause(uint8_t active)
{
  static uint8_t t_fault, n_zero, n_run, jammed;
  if (!active) { t_fault = n_zero = n_run = jammed = 0; return DIAG_OK; }
  if (!power_ok()) return DIAG_FAN;

  float ma = power_ma(), full = (float)curve()->ma10[CURVE_N - 1u] * 0.1f;
  uint8_t known = full > 0.0f;
  if (!known) full = RUN_MA_DEFAULT;

  if (n_zero >= NO_CURRENT_TICKS && ma > PULSE_MA) jammed = 1;     /* kesilip geri gelen akım: kalkma denemesi */
  if (known && ma > 1.5f * full && t_fault > 10u)  jammed = 1;     /* koruması olmayan fan sıkışınca fazla çeker */
  count(&t_fault, 1);
  count(&n_zero, ma < NO_CURRENT_MA);
  count(&n_run, ma > 0.5f * full);

  if (t_supply >= SUPPLY_TICKS)    return DIAG_NO_12V;
  if (jammed)                      return DIAG_JAMMED;
  if (n_run >= RUN_TICKS)          return DIAG_TACH;
  if (n_zero >= NO_CURRENT_TICKS)  return DIAG_NO_FAN;
  if (t_fault >= JAM_TICKS)        return DIAG_JAMMED;
  return DIAG_FAN;                                                 /* neden henüz belli değil */
}

/* Hava yolu: aynı hız için gereken duty ve akım, öğrenilen değerden ayrılıyor mu */
static uint8_t airflow_blocked(uint8_t regulating)
{
  static float   s_rpm, s_duty, s_ma;
  static uint8_t n_steady, n_over, n_under, blocked;
  float rpm = (float)fan_rpm(), duty = (float)fan_permille() * 0.1f, ma = power_ma();

  if (!regulating || rpm <= 0.0f) {
    s_rpm = rpm; s_duty = duty; s_ma = ma;
    n_steady = n_over = n_under = blocked = 0;
    air = (airflow_t){0};
    return 0;
  }
  s_rpm  += AIR_LPF * (rpm - s_rpm);
  s_duty += AIR_LPF * (duty - s_duty);
  s_ma   += AIR_LPF * (ma - s_ma);
  count(&n_steady, absf(rpm - s_rpm) < 0.02f * s_rpm && absf(duty - s_duty) < 2.0f);
  air.steady = n_steady >= AIR_STEADY;

  float want_ma = power_ok() ? curve_ma(s_rpm) : 0.0f, d_ma = want_ma > 0.0f ? s_ma - want_ma : 0.0f;
  air.duty_dev = s_duty - curve_duty(s_rpm);
  air.ma_dev   = want_ma > 0.0f ? 100.0f * d_ma / want_ma : 0.0f;
  if (!air.steady) return blocked;

  /* 1 = sınırda. Hangi yöne saptığı fandan fana değişir, ikisi de sayılır */
  float by_duty = absf(air.duty_dev) * 10.0f / (float)curve()->tol_duty_pm;
  float limit_ma = want_ma * (float)curve()->tol_ma_pm * 0.001f;
  if (limit_ma < AIR_MIN_MA) limit_ma = AIR_MIN_MA;
  float by_ma = want_ma > 0.0f ? absf(d_ma) / limit_ma : 0.0f;
  float worst = by_duty > by_ma ? by_duty : by_ma;

  count(&n_over, worst >= 1.0f);
  count(&n_under, worst < AIR_CLEAR_PART);
  if (n_over >= AIR_SET)    blocked = 1;
  if (n_under >= AIR_CLEAR) blocked = 0;
  return blocked && curve()->learned;                              /* hazır tabloyla yanlış uyarı vermesin */
}

void diag_step(void)
{
  fsm_state_t st = fsm_state();
  count(&t_supply, power_ok() && power_mv() < SUPPLY_MIN_MV);

  uint8_t air_bad = airflow_blocked(st == ST_AUTO || st == ST_MANUAL);
  code = fan_cause(fsm_faults() & FAULT_FAN);
  if (code == DIAG_OK) {
    if (t_supply >= SUPPLY_TICKS) code = DIAG_NO_12V;              /* fan daha gerekmeden haber ver */
    else if (air_bad)             code = DIAG_AIRFLOW;
  }
}

diag_t           diag_code(void)    { return code; }
const airflow_t *diag_airflow(void) { return &air; }
uint8_t          diag_warning(void) { return code != DIAG_OK && !(fsm_faults() & FAULT_FAN); }

const char *diag_name(void)
{
  static const char *const names[] = { "OK", "NO 12V", "NO FAN", "TACH WIRE", "JAMMED", "FAN", "AIRFLOW" };
  return names[code];
}
