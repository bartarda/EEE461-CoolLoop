#include "control.h"
#include "fan.h"

#define TS_S         0.1f       /* kontrol periyodu */
#define KP_DEFAULT           0.10f      /* % duty / rpm */
#define KI_DEFAULT           0.05f      /* % duty / (rpm*s) */
#define I_ZONE_RPM   200.0f     /* integral bu hatanın altında çalışır */
#define I_LIMIT      25.0f      /* integral en çok bu kadar % ekler */
#define DUTY_MIN     8.0f       /* dönen fan bunun üstünde durmuyor */
#define SLEW_RPM     30.0f      /* 100 ms'de en çok 30 rpm: 300 rpm/s */
#define KICK_DUTY    30.0f      /* duran fanı kaldırma duty'si */
#define OPEN_CHECK_PM 200       /* açık çevrimde takılma yalnız >= %20 duty'de aranır */
#define START_TICKS  30u        /* 3 s içinde kalkmazsa arıza */

static float   ref;             /* yumuşatılmış hedef, rpm */
static float   integ;           /* integral, % duty */
static uint8_t spinning;        /* fan bu çalıştırmada döndü mü */
static uint8_t start_cnt;       /* kalkış için beklenen tick */
static uint8_t fault;
static float   kp = KP_DEFAULT, ki = KI_DEFAULT;
static int     open_pm = -1;    /* >= 0: açık çevrim duty, binde */

/* 25.12.2026'da ölçülen duty -> rpm tablosu (artan ve azalan ortalaması) */
static float feedforward(float rpm)
{
  static const float n[] = { 335, 485, 770, 975, 1390, 1740, 2030 };
  static const float d[] = {  15,  20,  30,  40,   60,   80,  100 };
  const int last = (int)(sizeof n / sizeof n[0]) - 1;
  if (rpm <= n[0])    return d[0];
  if (rpm >= n[last]) return d[last];
  int i = 1;
  while (rpm > n[i]) i++;
  return d[i - 1] + (rpm - n[i - 1]) * (d[i] - d[i - 1]) / (n[i] - n[i - 1]);
}

static void set_duty(float pct) { fan_set_permille((uint16_t)(pct * 10.0f + 0.5f)); }

void control_step(int target_rpm, uint8_t full_speed)
{
  float n = (float)fan_rpm();

  if (target_rpm <= 0) {                          /* fan kapalı */
    ref = 0; integ = 0; spinning = 0; start_cnt = 0; fault = 0;
    fan_set_permille(0);
    return;
  }

  if (open_pm >= 0 && !full_speed) {              /* PC'den sabit duty: PI devre dışı */
    ref = 0; integ = 0;
    if (open_pm < OPEN_CHECK_PM) { spinning = 0; start_cnt = 0; fault = 0; }
    fan_set_permille((uint16_t)open_pm);
    if (open_pm < OPEN_CHECK_PM) return;          /* düşük duty'de fanın durması normal */
  }

  /* Takılma: dönüyorken darbeler kesildi (fan_rpm 1 s sonra 0 olur) ya da hiç kalkmadı */
  if (n > 0) { spinning = 1; start_cnt = 0; fault = 0; }
  else if (spinning) fault = 1;
  else if (start_cnt < START_TICKS) start_cnt++;
  else fault = 1;

  if (full_speed) {                               /* FAULT: PI devre dışı, tam hız */
    ref = n; integ = 0;
    fan_set_permille(1000);
    return;
  }
  if (open_pm >= 0) return;
  if (n <= 0) {                                   /* kalkış */
    ref = 0; integ = 0;
    set_duty(KICK_DUTY);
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
  float e = ref - n;
  float u = feedforward(ref) + kp * e + integ;
  uint8_t near_ref  = (step == 0.0f) && (e < I_ZONE_RPM) && (e > -I_ZONE_RPM);
  uint8_t saturated = (u >= 100.0f && e > 0) || (u <= DUTY_MIN && e < 0);
  if (near_ref && !saturated) integ += ki * TS_S * e;
  if (integ >  I_LIMIT) integ =  I_LIMIT;
  if (integ < -I_LIMIT) integ = -I_LIMIT;
  if (u > 100.0f)    u = 100.0f;
  if (u < DUTY_MIN)  u = DUTY_MIN;
  set_duty(u);
}

void control_set_gains(float new_kp, float new_ki) { kp = new_kp; ki = new_ki; integ = 0; }
void control_open_loop(int permille)               { open_pm = permille; }
uint8_t control_fan_fault(void) { return fault; }
