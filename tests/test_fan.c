#ifndef STM32F411xE      /* yalnız bilgisayarda derlenir; CubeIDE kart derlemesinde bu dosyayı boş görür */
/* PWM ve tach: duty adımı, hız doğruluğu, parazit, durma (FR-3, FR-4) */
#include "check.h"
#include "sim.h"
#include "fan.h"
#include "tim.h"
#include <math.h>

static double T = 6e6;                          /* µs */

static void edge(double t)
{
  TIM2->CNT = TIM2->CCR3 = (uint32_t)(uint64_t)t;
  HAL_TIM_IC_CaptureCallback(&htim2);
}
static uint32_t rpm_at(double t) { TIM2->CNT = (uint32_t)(uint64_t)t; return fan_rpm(); }

/* split: iki darbe aralığının oranı (mıknatıs dizilişi), jitter: µs, glitch: ek kenar olasılığı */
static double worst_error(double rpm, double secs, double split, double jitter, double glitch)
{
  double rev = 60e6 / rpm, end = T + secs * 1e6, worst = 0;
  for (int k = 0; T < end; k++) {
    T += rev * (k & 1 ? 1 - split : split);
    edge(T + jitter * (rand() / (double)RAND_MAX - 0.5));
    if (rand() / (double)RAND_MAX < glitch) edge(T + jitter + 50 + rand() % 3000);
    if (k > 8) {
      double e = fabs((double)rpm_at(T + 100) - rpm) / rpm * 100;
      if (e > worst) worst = e;
    }
  }
  return worst;
}

static void duty_register(void)
{
  sim_init(); fan_init();
  CHECK(TIM4->CCR1 == 3360, "acilista tam hiz degil: %u", TIM4->CCR1);
  int pm[] = { 0, 1, 2, 500, 501, 999, 1000, 1500 }, ccr[] = { 0, 3, 6, 1680, 1683, 3356, 3360, 3360 };
  for (int i = 0; i < 8; i++) {
    fan_set_permille((uint16_t)pm[i]);
    CHECK(TIM4->CCR1 == (uint32_t)ccr[i], "binde %d -> %u", pm[i], TIM4->CCR1);
  }
}

static void accuracy(void)                      /* sınır ±%2 */
{
  sim_init(); fan_init();
  double rpm[] = { 300, 600, 1200, 1800, 2100 };
  for (int i = 0; i < 5; i++) {
    double e = worst_error(rpm[i], 4, 0.5, 0, 0);
    CHECK(e < 0.2, "%.0f rpm: hata %%%.2f", rpm[i], e);
  }
}

static void noise(void)
{
  sim_init(); fan_init();
  double e;
  e = worst_error(1000, 3, 0.42, 0, 0);     CHECK(e < 2, "esit olmayan araliklar: %%%.2f", e);
  e = worst_error(1200, 5, 0.50, 20, 0.10); CHECK(e < 2, "%%10 parazit kenar: %%%.2f", e);
  e = worst_error(600, 5, 0.45, 20, 0.30);  CHECK(e < 2, "%%30 parazit kenar: %%%.2f", e);
}

static void stop_and_restart(void)
{
  sim_init(); fan_init();
  CHECK(rpm_at(T) == 0, "darbe yokken hiz var");
  worst_error(1000, 1, 0.5, 0, 0);
  CHECK(rpm_at(T + 0.9e6) > 0, "0.9 s sonra sifirlandi");
  CHECK(rpm_at(T + 1.1e6) == 0, "1.1 s sonra hala donuyor gorunuyor");
  CHECK(fan_us_since_pulse() == 1100000, "son darbeden beri %u us", fan_us_since_pulse());
  T += 4e6;
  edge(T);          CHECK(rpm_at(T + 10) == 0, "tek darbeyle hiz hesaplandi");
  edge(T += 30000); CHECK(rpm_at(T + 10) == 0, "iki darbeyle hiz hesaplandi");
  edge(T += 30000); CHECK(rpm_at(T + 10) == 1000, "ilk tur: %u rpm", rpm_at(T + 10));
}

static void counter_wrap(void)                  /* 32 bit µs sayacı 71.6 dakikada başa döner */
{
  sim_init(); fan_init();
  T = 4294967296.0 - 2e6;
  double e = worst_error(1700, 4, 0.5, 0, 0);
  CHECK(e < 0.2, "sayac tasarken hata %%%.2f", e);
}

int main(void)
{
  puts("fan");
  RUN(duty_register); RUN(accuracy); RUN(noise); RUN(stop_and_restart); RUN(counter_wrap);
  return total_failed;
}
#endif
