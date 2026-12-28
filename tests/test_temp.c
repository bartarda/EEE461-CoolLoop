#ifndef STM32F411xE      /* yalnız bilgisayarda derlenir; CubeIDE kart derlemesinde bu dosyayı boş görür */
/* Sıcaklık: gerilim -> derece, besleme düzeltmesi, kopuk hat (FR-1, FR-2, FR-10) */
#include "check.h"
#include "sim.h"
#include "fan.h"
#include "temp.h"

static void start(void) { sim_init(); fan_init(); temp_start(); }
static void ticks(int n) { while (n--) { sim_advance(100); temp_tick_pending(); } }

static void conversion(void)
{
  start();
  double t[] = { 10, 15, 23.6, 30, 45, 60, 70 };
  for (int i = 0; i < 7; i++) {
    W.temp_c = t[i];
    ticks(40);
    NEAR(temp_raw_c(), t[i], 0.06, "ham sicaklik");
    NEAR(temp_filt_c(), t[i], 0.06, "suzulmus sicaklik");
    CHECK(!temp_sensor_fault(), "%.1f C'de ariza cikti", t[i]);
  }
}

static void supply_change(void)                 /* USB 5V düşse de sonuç değişmemeli */
{
  start();
  W.temp_c = 25;
  double v[] = { 3100, 3300, 3400 };
  for (int i = 0; i < 3; i++) {
    W.vdda_mv = v[i];
    ticks(40);
    NEAR(temp_raw_c(), 25, 0.08, "sicaklik");
    NEAR(temp_vdda_mv(), v[i], 3, "VDDA");
  }
}

static void open_line(void)
{
  start();
  ticks(20);
  W.sensor_open = 1;
  int n = 0;
  while (!temp_sensor_fault() && n < 50) { ticks(1); n++; }
  CHECK(n == 10, "kopuk hat %d tick'te algilandi", n);          /* 1.0 s, sınır 2 s */
  W.sensor_open = 0;
  n = 0;
  while (temp_sensor_fault() && n < 50) { ticks(1); n++; }
  CHECK(n == 1, "ariza %d tick'te kalkti", n);
}

static void short_glitch_is_not_a_fault(void)
{
  start();
  ticks(20);
  for (int i = 0; i < 5; i++) {
    W.sensor_open = 1; ticks(9);
    W.sensor_open = 0; ticks(1);
    CHECK(!temp_sensor_fault(), "0.9 s'lik kesinti ariza sayildi");
  }
}

static void tick_counting(void)
{
  start();
  ticks(5);
  sim_advance(350);                             /* ana döngü 350 ms gecikti: 3 tick birikti, 2'si kaçtı */
  CHECK(temp_tick_pending() == 1, "tick yok");
  CHECK(temp_tick_pending() == 0, "tick iki kez geldi");
  CHECK(temp_ticks() == 8 && temp_missed() == 2, "tick %u, kacan %u", temp_ticks(), temp_missed());
}

static void statistics(void)
{
  start();
  temp_stats_t s;
  ticks(1);
  temp_stats(&s);
  CHECK(s.period_min == 0 && s.period_max == 0, "tek tick'le periyot hesaplandi");
  ticks(10);
  temp_stats(&s);
  CHECK(s.period_min == 100000 && s.period_max == 100000, "periyot %u-%u", s.period_min, s.period_max);
  NEAR(s.input_mv, 240, 0.6, "A0 gerilimi");
  CHECK(s.ripple_mv == 0 && s.spread_c == 0, "gurultusuz isaret oynuyor");
  W.noise_mv = 5;
  ticks(10);
  temp_stats(&s);
  CHECK(s.ripple_mv > 7 && s.ripple_mv < 11.5, "tepe-tepe %.1f mV", s.ripple_mv);
  CHECK(s.spread_c > 0 && s.spread_c < 0.3, "ortalamalarin oynamasi %.3f C", s.spread_c);
}

int main(void)
{
  puts("temp");
  RUN(conversion); RUN(supply_change); RUN(open_line); RUN(short_glitch_is_not_a_fault);
  RUN(tick_counting); RUN(statistics);
  return total_failed;
}
#endif
