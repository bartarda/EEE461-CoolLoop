#include "learn.h"
#include "curve.h"
#include "fan.h"
#include "power.h"

/* Süreler kontrol tick'i (100 ms) cinsinden */
#define MIN_WAIT     20u               /* her noktada en az 2 s */
#define MAX_WAIT     120u              /* oturmazsa en çok 12 s bekle */
#define SPIN_LIMIT   40u               /* %100'de 4 s içinde dönmezse fan yok */
#define AVERAGE      10u               /* 1 s ortalama */
#define STOP_WAIT    20u
#define STOP_STEP    10u               /* binde: 1 puan */
#define REST_WAIT    30u
#define REST_LIMIT   200u              /* %0'da 20 s sonra hâlâ dönüyorsa bu fan durmuyor */
#define START_WAIT   20u
#define START_STEP   20u
#define START_MAX    600u

typedef enum { IDLE, POINTS, STOPPING, REST, STARTING } phase_t;

static phase_t  phase;
static uint8_t  result;
static curve_t  c;
static uint32_t i, t, n_avg;           /* nokta, noktadaki süre, ortalamaya giren ölçüm */
static uint32_t old[10];               /* son 1 s'nin hızları */
static uint32_t sum_rpm, last_rpm;
static float    sum_ma;
static uint16_t duty;

static void set(uint32_t pm)
{
  duty = (uint16_t)pm;
  fan_set_permille(duty);
  t = 0; n_avg = 0; sum_rpm = 0; sum_ma = 0;
}

static void finish(uint8_t r)
{
  phase = IDLE;
  result = r;
  if (r == LEARN_OK) {
    c.learned = 1;
    curve_save(&c);
  }
}

/* Bazı fanlar %0'da bile en düşük hızında döner: durma ve kalkış duty'si yok */
static void finish_never_stops(void) { c.stop_pm = 0; c.start_pm = 0; finish(LEARN_OK); }

void learn_start(void)
{
  c = *curve();                        /* uyarı sınırları kalsın, ölçülenler yenilensin */
  for (uint32_t k = 0; k < CURVE_N; k++) { c.rpm[k] = 0; c.ma10[k] = 0; }
  phase = POINTS;
  result = LEARN_NONE;
  i = CURVE_N - 1u;                    /* %100'den aşağı: fan kesin dönsün */
  set(1000);
}

void learn_stop(void) { if (phase != IDLE) finish(LEARN_STOPPED); }

static void step_points(uint32_t rpm)
{
  uint32_t second_ago = old[t % 10u];
  if (n_avg == 0) {
    if (t < MIN_WAIT) return;
    if (rpm == 0) {
      if (i < CURVE_N - 1u) {                           /* bu duty'de duruyor: bir önceki nokta sınır */
        c.stop_pm = (uint16_t)(curve_point[i + 1u] * 10u);
        phase = REST;
        set(0);
      }
      else if (t >= SPIN_LIMIT) finish(LEARN_NO_FAN);
      return;
    }
    uint32_t d = rpm > second_ago ? rpm - second_ago : second_ago - rpm;
    if (d > 3u + rpm / 200u && t < MAX_WAIT) return;                     /* henüz oturmadı */
  }
  sum_rpm += rpm;
  sum_ma  += power_ma();
  if (++n_avg < AVERAGE) return;

  c.rpm[i] = (uint16_t)(sum_rpm / AVERAGE);
  if (power_ok()) {
    float ma10 = sum_ma * 10.0f / (float)AVERAGE;
    c.ma10[i] = (uint16_t)(ma10 < 1.0f ? 1.0f : ma10);
  }
  if (i > 0) { i--; set(curve_point[i] * 10u); return; }
  if (c.rpm[0] > c.rpm[CURVE_N - 1u] * 8u / 10u) { finish(LEARN_NO_PWM); return; }
  phase = STOPPING;
  c.stop_pm = duty;
  last_rpm = rpm;
  set(duty - STOP_STEP);
}

void learn_step(void)
{
  if (phase == IDLE) return;
  uint32_t rpm = fan_rpm();
  t++;

  switch (phase) {
    case POINTS:
      step_points(rpm);
      break;

    case STOPPING:                                     /* 1'er puan in; hız birden dörtte bir düşerse duruyor demektir */
      if (t < STOP_WAIT) break;
      if (rpm < last_rpm * 3u / 4u || duty == 0) {
        if (rpm >= last_rpm * 3u / 4u) { finish_never_stops(); break; }
        phase = REST;
        set(0);
      } else {
        c.stop_pm = duty;
        last_rpm = rpm;
        set(duty > STOP_STEP ? duty - STOP_STEP : 0u);
      }
      break;

    case REST:
      if (rpm > 0 && t >= REST_LIMIT) { finish_never_stops(); break; }
      if (t < REST_WAIT || rpm > 0) break;
      phase = STARTING;
      set(c.stop_pm);
      break;

    case STARTING:                                     /* duran fan hangi duty'de kalkıyor */
      if (rpm > 0) { c.start_pm = duty; finish(LEARN_OK); break; }
      if (t < START_WAIT) break;
      if (duty >= START_MAX) { finish(LEARN_NO_FAN); break; }
      set(duty + START_STEP);
      break;

    default: break;
  }
  old[t % 10u] = rpm;
}

uint8_t learn_active(void) { return phase != IDLE; }
uint8_t learn_result(void) { return result; }

uint8_t learn_progress(void)
{
  switch (phase) {
    case POINTS:   return (uint8_t)((CURVE_N - 1u - i) * 8u);             /* 0-56 */
    case STOPPING: return (uint8_t)(64u + (150u - (duty > 150u ? 150u : duty)) / 8u);
    case REST:     return 84u;
    case STARTING: return (uint8_t)(88u + (duty > 220u ? 11u : duty / 20u));
    default:       return 100u;
  }
}
