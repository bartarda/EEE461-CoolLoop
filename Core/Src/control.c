#include "control.h"
#include "curve.h"
#include "fan.h"

#define TS_S         0.1f       /* kontrol periyodu */
#define KP_DEFAULT   0.10f      /* % duty / rpm */
#define KI_DEFAULT   0.05f      /* % duty / (rpm*s) */
#define I_ZONE_RPM   200.0f     /* integral bu hatanın altında çalışır */
#define I_LIMIT      25.0f      /* integral en çok bu kadar % ekler */
#define SLEW_RPM     30.0f      /* 100 ms'de en çok 30 rpm: 300 rpm/s */
#define KICK_MIN     30.0f
#define OPEN_CHECK_PM 200       /* açık çevrimde takılma yalnız >= %20 duty'de aranır */
#define SPIN_TICKS   12u        /* darbeler 1.2 s kesilmeden gelince "dönüyor": son darbe 1 s daha hız gösterir */
#define START_TICKS  25u        /* 2.5 s içinde kalkmazsa arıza (açılış testi 3 s sürer) */

static float   ref;             /* yumuşatılmış hedef, rpm */
static float   integ;           /* integral, % duty */
static uint8_t spinning;        /* fan bu çalıştırmada döndü mü */
static uint8_t start_cnt;       /* kalkış için darbesiz beklenen tick */
static uint8_t alive;           /* art arda hız ölçülen tick */
static uint8_t running;         /* 0 = fan kapalıydı, bu tick'te açılıyor */
static uint8_t fault;
static uint16_t detect_ms;      /* arızanın ne kadar sürede algılandığı */
static float   kp = KP_DEFAULT, ki = KI_DEFAULT;
static int     open_pm = -1;    /* >= 0: açık çevrim duty, binde */

/* Fana göre değişenler öğrenilen eğriden gelir (curve.c) */
static float duty_min(void)  { return (float)curve()->stop_pm * 0.1f + 1.0f; }       /* dönen fan bunun üstünde durmuyor */
static float duty_kick(void)                                                        /* duran fanı kaldırma duty'si */
{
  float d = (float)curve()->start_pm * 0.1f + 10.0f;
  return d < KICK_MIN ? KICK_MIN : (d > 100.0f ? 100.0f : d);
}

static void set_fault(void)
{
  if (!fault) {
    uint32_t ms = fan_us_since_pulse() / 1000u;
    detect_ms = (ms > 0xFFFFu) ? 0xFFFFu : (uint16_t)ms;
  }
  fault = 1;
}

static void set_duty(float pct) { fan_set_permille((uint16_t)(pct * 10.0f + 0.5f)); }

void control_step(int target_rpm, uint8_t full_speed)
{
  if (target_rpm <= 0) {                          /* fan kapalı */
    ref = 0; integ = 0; spinning = 0; start_cnt = 0; fault = 0; alive = 0; running = 0;
    fan_set_permille(0);
    return;
  }

  /* Fan kapatılınca tach hemen susabiliyor ve son hız 1 s daha okunuyor (28.12 kaydı). Yeniden
     açarken o eski değer "dönüyor" sayılmasın: hız yeni darbelerle ölçülsün. */
  if (!running) { running = 1; fan_forget(); }
  float n = (float)fan_rpm();

  if (open_pm >= 0 && !full_speed) {              /* PC'den sabit duty: PI devre dışı */
    ref = 0; integ = 0;
    if (open_pm < OPEN_CHECK_PM) { spinning = 0; start_cnt = 0; fault = 0; alive = 0; }
    fan_set_permille((uint16_t)open_pm);
    if (open_pm < OPEN_CHECK_PM) return;          /* düşük duty'de fanın durması normal */
  }

  /* Takılma: dönüyorken darbeler kesildi (fan_rpm 1 s sonra 0 olur) ya da hiç kalkmadı */
  if (n > 0) {
    if (alive < SPIN_TICKS) alive++;
    if (alive >= SPIN_TICKS) { spinning = 1; start_cnt = 0; fault = 0; }
  }
  else {
    alive = 0;
    if (spinning || start_cnt >= START_TICKS) set_fault();
    else start_cnt++;
  }

  if (full_speed) {                               /* açılış testi ve FAULT: PI devre dışı */
    ref = n; integ = 0;
    fan_set_permille(1000);
    return;
  }
  if (open_pm >= 0) return;
  if (n <= 0) {                                   /* kalkış */
    ref = 0; integ = 0;
    set_duty(fault ? 100.0f : duty_kick());       /* takıldıysa hemen tam güç */
    return;
  }

  /* Hedefe en çok 300 rpm/s ile yaklaş */
  if (ref <= 0) ref = n;
  float step = (float)target_rpm - ref;
  if (step >  SLEW_RPM) step =  SLEW_RPM;
  if (step < -SLEW_RPM) step = -SLEW_RPM;
  ref += step;

  /* PI + ileri besleme. İntegral yalnız rampa bitip hedefe yaklaşınca çalışır;
     yoksa hızlanma sırasındaki gecikmeyi biriktirip hedefi aşar. */
  float e = ref - n, d_min = duty_min();
  float u = curve_duty(ref) + kp * e + integ;
  uint8_t near_ref  = (step == 0.0f) && (e < I_ZONE_RPM) && (e > -I_ZONE_RPM);
  uint8_t saturated = (u >= 100.0f && e > 0) || (u <= d_min && e < 0);
  if (near_ref && !saturated) integ += ki * TS_S * e;
  if (integ >  I_LIMIT) integ =  I_LIMIT;
  if (integ < -I_LIMIT) integ = -I_LIMIT;
  if (u > 100.0f)    u = 100.0f;
  if (u < d_min)     u = d_min;
  set_duty(u);
}

void control_reset(void) { ref = 0; integ = 0; spinning = 0; start_cnt = 0; fault = 0; alive = 0; running = 0; open_pm = -1; }
void control_set_gains(float new_kp, float new_ki) { kp = new_kp; ki = new_ki; integ = 0; }
void control_open_loop(int permille)               { open_pm = permille; }
uint8_t  control_is_open_loop(void)               { return open_pm >= 0; }
uint8_t  control_fan_fault(void)                  { return fault; }
uint16_t control_detect_ms(void)                  { return detect_ms; }
