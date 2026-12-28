#ifndef STM32F411xE      /* yalnız bilgisayarda derlenir; CubeIDE kart derlemesinde bu dosyayı boş görür */
/* PI hız kontrolü: ölçülen fan modeli, zaman sabiti ve gücü değişirken (FR-5, FR-7) */
#include "check.h"
#include "sim.h"
#include "control.h"
#include "fan.h"
#include <math.h>

static void hold(int rpm, double s) { for (int i = 0; i < s * 10; i++) { sim_advance(100); control_step(rpm, 0); } }

static void one_fan(double tau, double gain)
{
  W.fan_tau_s = tau; W.fan_gain = gain;
  hold(600, 15);
  CHECK(!control_fan_fault(), "tau %.1f, guc %.2f: ariza", tau, gain);

  double settle = 0, peak = 0;                  /* 600 -> 1500 rpm */
  for (int i = 1; i <= 150; i++) {
    hold(1500, 0.1);
    if (fabs(sim_rpm - 1500) > 75) settle = i / 10.0;
    if (sim_rpm > peak) peak = sim_rpm;
  }
  CHECK(settle <= 8.0, "tau %.1f, guc %.2f: %%5 bandina %.1f s", tau, gain, settle);
  CHECK(peak <= 1650, "tau %.1f, guc %.2f: tepe %.0f rpm", tau, gain, peak);

  int target[] = { 500, 800, 1100, 1400, 1700 };
  for (int k = 0; k < 5; k++) {
    if (gain * 2030 < target[k] * 1.02) continue;           /* zayıf fan bu hıza çıkamaz */
    hold(target[k], 12);
    double worst = 0;
    for (int i = 0; i < 50; i++) {
      hold(target[k], 0.1);
      double e = fabs(sim_rpm - target[k]) / target[k] * 100;
      if (e > worst) worst = e;
    }
    CHECK(worst <= 3, "tau %.1f, guc %.2f: %d rpm'de hata %%%.1f", tau, gain, target[k], worst);
  }
}

static void speed_regulation(void)
{
  sim_init(); fan_init(); fan_set_permille(0); sim_advance(3000);
  double tau[] = { 0.7, 1.2, 3.0 }, gain[] = { 0.85, 1.0, 1.15 };
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) one_fan(tau[i], gain[j]);
}

static void stall(void)                         /* sınır 2 s */
{
  sim_init(); fan_init();
  int target[] = { 500, 1000, 1700 };
  for (int k = 0; k < 3; k++) {
    W.rotor_blocked = 0; control_step(0, 0); hold(target[k], 15);
    W.rotor_blocked = 1;
    double t0 = sim_us;
    while (!control_fan_fault() && sim_us - t0 < 5e6) hold(target[k], 0.1);
    double s = (sim_us - t0) / 1e6;
    CHECK(s <= 1.25, "%d rpm'de takilma %.1f s'de algilandi", target[k], s);
    CHECK(control_detect_ms() >= 1000 && control_detect_ms() <= 1150, "bildirilen sure %u ms", control_detect_ms());
    W.rotor_blocked = 0;
    for (int i = 0; i < 20; i++) { sim_advance(100); control_step(2100, 1); }
    CHECK(!control_fan_fault(), "serbest kalinca ariza kalkmadi");
  }
}

static void restart_while_coasting(void)       /* 28.12: öğrenmeden 1 s sonra 600 rpm istenince yanlış FAN alarmı */
{
  double tau[] = { 0.7, 2.5, 4.0 }, wait[] = { 0, 0.5, 0.7 };
  int before[] = { 270, 600, 1500 };
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) for (int k = 0; k < 3; k++) {
    sim_init(); fan_init(); control_reset();
    W.fan_tau_s = tau[i]; W.restart_s = wait[j];
    hold(before[k], 15);
    for (int ms = 1; ms <= 30; ms++) {
      hold(0, ms / 10.0);
      int bad = 0;
      for (int n = 0; n < 60; n++) { hold(600, 0.1); bad |= control_fan_fault(); }
      CHECK(!bad, "tau %.1f, bekleme %.1f: %d rpm'den %.1f s kapali kalinca yanlis ariza", tau[i], wait[j], before[k], ms / 10.0);
    }
    hold(600, 15);
    NEAR(sim_rpm, 600, 12, "yeniden kalkinca hiz");
  }
}

static void never_starts(void)                  /* adaptör takılı değil */
{
  sim_init(); W.fan_power = 0; fan_init();
  int n = 0;
  while (!control_fan_fault() && n < 100) { hold(1000, 0.1); n++; }
  CHECK(n == 26, "%d tick'te algilandi", n);
  control_step(0, 0);
  CHECK(!control_fan_fault(), "fan kapaliyken ariza");
}

static void open_loop(void)
{
  sim_init(); fan_init();
  control_open_loop(500);
  hold(1000, 10);
  CHECK(fan_permille() == 500 && control_is_open_loop(), "duty %u", fan_permille());
  control_open_loop(50);                        /* %5: fan durur, arıza sayılmaz */
  hold(1000, 10);
  CHECK(sim_rpm < 1 && !control_fan_fault(), "dusuk duty: %.0f rpm, ariza %d", sim_rpm, control_fan_fault());
  control_open_loop(-1);
  hold(1000, 15);
  NEAR(sim_rpm, 1000, 10, "PI'ye donunce hiz");
}

static void full_speed(void)
{
  sim_init(); fan_init(); hold(600, 10);
  for (int i = 0; i < 50; i++) { sim_advance(100); control_step(2100, 1); }
  CHECK(fan_permille() == 1000, "duty %u", fan_permille());
  NEAR(sim_rpm, 2030, 40, "tam hiz");
}

int main(void)
{
  puts("control");
  RUN(speed_regulation); RUN(stall); RUN(restart_while_coasting); RUN(never_starts); RUN(open_loop); RUN(full_speed);
  return total_failed;
}
#endif
