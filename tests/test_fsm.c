#ifndef STM32F411xE      /* yalnız bilgisayarda derlenir; CubeIDE kart derlemesinde bu dosyayı boş görür */
/* Durum makinesi ve fan eğrisi (FR-6, FR-7, FR-8, FR-10) */
#include "check.h"
#include "fsm.h"
#include <string.h>

static void steps(int n, float t) { while (n--) fsm_step(t, 0, 0); }
static void to_auto(float t) { fsm_init(); steps(30, t); }
#define STATE(s) CHECK(fsm_state() == (s), "durum %s, beklenen " #s, fsm_state_name())

static void self_test(void)
{
  fsm_init();
  steps(29, 35);
  STATE(ST_INIT);
  CHECK(fsm_full_speed() && fsm_target_rpm() == 2100, "acilis testinde tam hiz yok");
  steps(1, 35);
  STATE(ST_AUTO);
  to_auto(22);
  STATE(ST_STANDBY);
  CHECK(fsm_target_rpm() == 0 && !fsm_full_speed(), "STANDBY'da fan kapali degil");
}

static void fan_curve(void)
{
  to_auto(30);
  struct { float t; int rpm; } p[] = { {30, 500}, {29, 500}, {28, 500}, {31, 580}, {32.5f, 700}, {37.5f, 1100}, {45, 1700}, {52, 1700} };
  for (int i = 0; i < 8; i++) {
    steps(1, p[i].t);
    STATE(ST_AUTO);
    CHECK(fsm_target_rpm() == p[i].rpm, "%.1f C -> %d rpm", p[i].t, fsm_target_rpm());
  }
  fsm_set_t_on_x2(61);                          /* 30.5 °C */
  steps(1, 31);
  CHECK(fsm_target_rpm() == 540, "T_on 30.5: %d rpm", fsm_target_rpm());
}

static void standby_hysteresis(void)            /* T_on − 2 °C'de durur, T_on'da kalkar */
{
  to_auto(30);
  steps(5, 28.0f);  STATE(ST_AUTO);
  steps(1, 27.99f); STATE(ST_STANDBY);
  steps(5, 29.99f); STATE(ST_STANDBY);
  steps(1, 30.0f);  STATE(ST_AUTO);
}

static void t_on_steps(void)
{
  to_auto(22);
  fsm_encoder(1);
  CHECK(fsm_t_on_x2() == 61, "bir centik: %d", fsm_t_on_x2());
  fsm_encoder(100);
  CHECK(fsm_t_on_x2() == 80, "ust sinir: %d", fsm_t_on_x2());
  fsm_encoder(-100);
  CHECK(fsm_t_on_x2() == 50, "alt sinir: %d", fsm_t_on_x2());
  CHECK(!fsm_set_t_on_x2(49) && !fsm_set_t_on_x2(81) && fsm_set_t_on_x2(75) && fsm_t_on_x2() == 75, "PC siniri");
}

static void manual_steps(void)
{
  to_auto(31);
  fsm_button();
  steps(1, 31);
  STATE(ST_MANUAL);
  CHECK(fsm_target_rpm() == 600, "580 rpm 50'nin katina yuvarlanmadi: %d", fsm_target_rpm());
  fsm_encoder(10);  steps(1, 31); CHECK(fsm_target_rpm() == 1100, "10 centik: %d", fsm_target_rpm());
  fsm_encoder(100); steps(1, 31); CHECK(fsm_target_rpm() == 1700, "ust sinir: %d", fsm_target_rpm());
  fsm_encoder(-100); steps(1, 31); CHECK(fsm_target_rpm() == 500, "alt sinir: %d", fsm_target_rpm());
  CHECK(!fsm_set_rpm(499) && !fsm_set_rpm(1701) && fsm_set_rpm(1234), "PC siniri");
  steps(3, 10);     STATE(ST_MANUAL);           /* MANUAL'da sıcaklık fanı durdurmaz */
  fsm_button();     steps(1, 10); STATE(ST_STANDBY);
  fsm_button();     steps(1, 10); STATE(ST_MANUAL);
  CHECK(fsm_target_rpm() == 1000, "STANDBY'dan MANUAL: %d", fsm_target_rpm());
}

static void over_temperature(void)
{
  to_auto(50);
  steps(1, 59.9f); STATE(ST_AUTO);
  steps(1, 60.0f); STATE(ST_FAULT);
  CHECK(fsm_faults() == FAULT_OVERTEMP && fsm_full_speed(), "bayrak %02X", fsm_faults());
  steps(1, 58.5f); STATE(ST_FAULT);
  steps(1, 58.0f); STATE(ST_AUTO);
}

static void faults_from_every_state(void)
{
  to_auto(22);              fsm_step(22, 1, 0); STATE(ST_FAULT); steps(1, 22); STATE(ST_AUTO); steps(1, 22); STATE(ST_STANDBY);
  to_auto(35);              fsm_step(35, 0, 1); STATE(ST_FAULT); fsm_step(35, 1, 0); STATE(ST_FAULT);
  CHECK(fsm_faults() == FAULT_SENSOR, "bayrak %02X", fsm_faults());
  steps(1, 35); STATE(ST_AUTO);
  fsm_button(); steps(1, 35); fsm_step(35, 0, 1); STATE(ST_FAULT);
  CHECK(!fsm_set_manual(1) && !fsm_set_manual(0), "FAULT'ta mod komutu kabul edildi");
  fsm_button(); STATE(ST_FAULT);
  fsm_init(); fsm_step(22, 0, 1); STATE(ST_FAULT);
}

int main(void)
{
  puts("fsm");
  RUN(self_test); RUN(fan_curve); RUN(standby_hysteresis); RUN(t_on_steps); RUN(manual_steps);
  RUN(over_temperature); RUN(faults_from_every_state);
  return total_failed;
}
#endif
