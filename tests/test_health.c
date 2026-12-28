#ifndef STM32F411xE      /* yalnız bilgisayarda derlenir; CubeIDE kart derlemesinde bu dosyayı boş görür */
/* v1.1: fanı öğrenme, arıza nedeni, hava yolu, yedek sıcaklık sensörü (sanal kartta) */
#include "check.h"
#include "sim.h"
#include "alarm.h"
#include "app.h"
#include "control.h"
#include "curve.h"
#include "diag.h"
#include "fan.h"
#include "fsm.h"
#include "learn.h"
#include "power.h"
#include "proto.h"
#include "temp.h"
#include <math.h>
#include <string.h>

#define SCREEN(row, text) CHECK(strncmp(sim_lcd(row), text, strlen(text)) == 0, "satir %d: [%s], beklenen [%s]", row, sim_lcd(row), text)
#define STATE(s) CHECK(fsm_state() == (s), "durum %s, beklenen " #s, fsm_state_name())
#define DIAG(d) CHECK(diag_code() == (d), "teshis %s, beklenen " #d, diag_name())
#define WAIT(cond, limit_s) wait_for(({ int f(void) { return (cond); } f; }), limit_s)

/* ---- PC tarafı ---- */
static uint8_t health[32], curve1[32], curve2[32];
static int     n_health, n_curve, last_ack = -1;
static void pc_receive(const uint8_t *p, int n)
{
  static uint8_t b[256];
  static int len;
  while (n--) {
    b[len++] = *p++;
    if (b[0] != 0xA5) { len = 0; continue; }
    if (len < 2 || len < b[1] + 6) continue;
    if (b[2] == MSG_HEALTH) { n_health++; memcpy(health, b + 4, 20); CHECK(b[1] == 20, "health %d byte", b[1]); }
    if (b[2] == MSG_CURVE)  { n_curve++; memcpy(b[4] ? curve2 : curve1, b + 4, b[1]); CHECK(b[1] == (b[4] ? 26 : 25), "egri %d byte", b[1]); }
    if (b[2] == MSG_ACK)    last_ack = b[6];
    len = 0;
  }
}
static int u16(const uint8_t *p) { return p[0] | p[1] << 8; }
static int i16(const uint8_t *p) { return (int16_t)u16(p); }

static int command(uint8_t type, const void *data, uint8_t len)
{
  static uint8_t seq;
  uint8_t b[16] = { 0xA5, len, type, ++seq };
  memcpy(b + 4, data, len);
  uint16_t c = proto_crc16(b + 1, len + 3u);
  b[4 + len] = (uint8_t)c; b[5 + len] = (uint8_t)(c >> 8);
  last_ack = -1;
  sim_uart_in(b, len + 6);
  sim_run(30);
  return last_ack;
}

static uint16_t boot_ina = 219;
static double   boot_temp = 34, boot_top = 2030, boot_power = 1, boot_chip = 31;
static void boot(void)
{
  sim_init();
  W.ina = boot_ina; W.fan_top = boot_top; W.fan_power = (uint8_t)boot_power; W.chip_c = boot_chip;
  sim_uart_out = pc_receive;
  if (setjmp(sim_reset_jmp)) { CHECK(0, "watchdog beklenmedik reset yapti, t = %.1f s", sim_us / 1e6); fflush(stdout); _exit(1); }
  W.temp_c = boot_temp;
  app_init();
  sim_run(4000);
}
static void push(uint8_t *pin, double ms) { *pin = 0; sim_run(ms); *pin = 1; sim_run(100); }

/* Koşul sağlanana kadar çalıştırır, geçen saniyeyi verir */
static double wait_for(int (*f)(void), double limit_s)
{
  double t0 = sim_us;
  while (!f() && sim_us - t0 < limit_s * 1e6) sim_run(20);
  return (sim_us - t0) / 1e6;
}

static double learn_now(void)
{
  uint8_t on = 1;
  CHECK(command(CMD_LEARN, &on, 1) == ACK_OK, "ogrenme baslamadi: %d", last_ack);
  double s = WAIT(!learn_active(), 200);
  sim_run(100);
  return s;
}

static void manual(int rpm, double s)
{
  if (fsm_state() != ST_MANUAL) push(&W.key, 100);
  STATE(ST_MANUAL);
  fsm_set_rpm(rpm);
  sim_run(s * 1000);
}

/* ---- Öğrenme ---- */
static void learns_our_fan(void)
{
  boot();
  push(&W.blue, 2300);                          /* mavi buton 2 s basılı */
  STATE(ST_LEARN);
  SCREEN(0, "LEARN FAN");
  double s = WAIT(!learn_active(), 200) + 0.4;
  CHECK(s < 90, "%.0f s surdu", s);
  sim_run(300);
  SCREEN(1, "LEARNED ");
  CHECK(fsm_state() == ST_AUTO || fsm_state() == ST_STANDBY, "sonra: %s", fsm_state_name());
  const curve_t *c = curve();
  CHECK(c->learned && learn_result() == LEARN_OK, "sonuc %u", learn_result());
  for (uint32_t i = 0; i < CURVE_N; i++) {
    double want = sim_fan_speed(curve_point[i], 1000);
    NEAR(c->rpm[i], want, want * 0.015 + 4, "ogrenilen rpm");
    NEAR(c->ma10[i] / 10.0, 5 + 90 * pow(want / 2030, 2), 2, "ogrenilen mA");
  }
  CHECK(c->stop_pm >= 80 && c->stop_pm <= 120, "durma duty'si %u", c->stop_pm);
  CHECK(c->start_pm >= 120 && c->start_pm <= 170, "kalkis duty'si %u", c->start_pm);
  printf("       %.0f s: %d-%d rpm, durma %%%.0f, kalkis %%%.0f\n", s, curve_rpm_min(), curve_rpm_max(), c->stop_pm / 10.0, c->start_pm / 10.0);
  CHECK(n_curve == 2 && curve1[8] == 100 && u16(curve1 + 9 + 14) == c->rpm[7] && u16(curve2 + 1 + 14) == c->ma10[7] && curve2[17] == 1, "PC'ye giden egri yanlis");

  curve_t learned = *c;                         /* elektrik kesilip gelse de kayıt durur */
  curve_t other; curve_default(&other);
  CHECK(memcmp(&learned, &other, sizeof other) != 0, "hazir tabloyla ayni");
  curve_init();
  CHECK(memcmp(curve(), &learned, sizeof learned) == 0, "Flash'tan geri gelmedi");
  CHECK(sim_erases == 0, "gereksiz silme");
}

static double settle(int rpm, double *peak)     /* ±%5'e girip kalma süresi */
{
  double t0 = sim_us, last_out = sim_us;
  *peak = 0;
  fsm_set_rpm(rpm);
  while (sim_us - t0 < 15e6) {
    sim_run(20);
    if (sim_rpm > *peak) *peak = sim_rpm;
    if (fabs(sim_rpm - rpm) > 0.05 * rpm) last_out = sim_us;
  }
  return (last_out - t0) / 1e6;
}

static void learns_another_fan(void)            /* demo: başka fan tak, öğret, sür */
{
  boot_top = 3000; boot();
  manual(600, 10);
  double peak, before = settle(1500, &peak), peak0 = peak;
  fsm_set_rpm(600); sim_run(8000);
  learn_now();
  STATE(ST_MANUAL);                             /* girdiği moda döner */
  NEAR(curve_rpm_max(), 3000, 40, "en yuksek hiz");
  fsm_set_rpm(600); sim_run(10000);
  double after = settle(1500, &peak);
  printf("       600->1500: once %.1f s, tepe %.0f; ogrendikten sonra %.1f s, tepe %.0f\n", before, peak0, after, peak);
  CHECK(after <= 8 && peak <= 1650, "%.1f s, tepe %.0f", after, peak);
  static const int targets[] = { 600, 1000, 1500, 1700 };
  for (int i = 0; i < 4; i++) { fsm_set_rpm(targets[i]); sim_run(12000); NEAR(sim_rpm, targets[i], targets[i] * 0.03, "hiz"); }
  CHECK(fsm_faults() == 0, "ariza %u", fsm_faults());
}

static void learns_a_slow_fan(void)             /* 1200 rpm'lik fan: 1700 hedefi 1140'ta sınırlanır */
{
  boot_top = 1200; boot();
  manual(1000, 5);
  learn_now();
  fsm_set_rpm(1700); sim_run(15000);
  CHECK(fsm_target_rpm() < 1200 && fsm_target_rpm() > 1100, "hedef %d", fsm_target_rpm());
  NEAR(sim_rpm, fsm_target_rpm(), 0.03 * 1140, "hiz");
}

static void learns_fans_that_never_stop(void)   /* %0 duty'de bile dönen fanlar: öğrenme asılı kalmasın */
{
  for (int k = 0; k < 2; k++) {
    boot(); W.floor_rpm = k ? 0 : 420; W.zero_rpm = k ? 600 : 0;
    manual(1000, 3);
    double s = learn_now();
    CHECK(learn_result() == LEARN_OK && curve()->stop_pm == 0 && curve()->start_pm == 0, "%d: sonuc %u, durma %u", k, learn_result(), curve()->stop_pm);
    CHECK(s < 120, "%.0f s", s);
    fsm_set_rpm(1000); sim_run(12000);
    STATE(ST_MANUAL); NEAR(sim_rpm, 1000, 30, "hiz");
    if (k == 0) { push(&W.key, 100); sim_run(3000); }
  }
}

static void learning_can_fail(void)
{
  boot(); manual(1000, 3);
  uint8_t on = 1;
  W.tach_open = 1;                              /* hız ölçülemiyor */
  sim_run(200);
  CHECK(command(CMD_LEARN, &on, 1) == ACK_OK, "baslamadi");
  WAIT(!learn_active(), 20); sim_run(300);
  CHECK(learn_result() == LEARN_NO_FAN && !curve()->learned, "sonuc %u", learn_result());
  SCREEN(1, "LEARN: NO SPIN");
  W.tach_open = 0; sim_run(6000);
  STATE(ST_MANUAL);

  W.pwm_open = 1;                               /* PWM kablosu kopuk: hız değişmiyor */
  learn_now();
  CHECK(learn_result() == LEARN_NO_PWM && !curve()->learned, "sonuc %u", learn_result());
  W.pwm_open = 0; sim_run(3000);

  command(CMD_LEARN, &on, 1); sim_run(5000);    /* topuz yarıda keser, sistem sürer */
  push(&W.key, 100);
  CHECK(!learn_active() && learn_result() == LEARN_STOPPED && !curve()->learned, "topuz durdurmadi");
  sim_run(8000);
  STATE(ST_MANUAL); NEAR(sim_rpm, 1000, 30, "kesildikten sonra hiz");

  command(CMD_LEARN, &on, 1); sim_run(30000);   /* öğrenirken aşırı sıcaklık: hemen tam hız */
  W.temp_c = 70; sim_run(2500);
  STATE(ST_FAULT);
  CHECK(!learn_active() && fan_permille() == 1000, "duty %u", fan_permille());
  uint8_t bad = 7;
  CHECK(command(CMD_LEARN, &on, 1) == ACK_BAD_STATE && command(CMD_LEARN, &bad, 1) == ACK_BAD_VALUE, "yanlis komut kabul edildi");
}

static void learning_stopped_at_rest(void)      /* fan dururken kesilirse yanlış arıza çıkmasın */
{
  boot(); manual(1000, 3);
  uint8_t on = 1, off = 0;
  command(CMD_LEARN, &on, 1);
  WAIT(learn_progress() == 84, 120); sim_run(2500);
  CHECK(sim_rpm < 60, "fan durmadi: %.0f", sim_rpm);
  command(CMD_LEARN, &off, 1);
  for (int i = 0; i < 80 && !fails; i++) { sim_run(100); CHECK(fsm_state() == ST_MANUAL, "%.1f s: %s, rpm %.0f, duty %u, ariza %u", i / 10.0, fsm_state_name(), sim_rpm, fan_permille(), fsm_faults()); }
  NEAR(sim_rpm, 1000, 30, "hiz");
}

static void restart_while_coasting(void)       /* yavaşlayıp duran fana yeniden hedef: hangi anda gelirse gelsin arıza yok */
{
  boot_temp = 24; boot();
  for (int i = 0; i < 40 && !fails; i++) {
    manual(600, 6);
    push(&W.key, 100); STATE(ST_STANDBY);
    sim_run(i * 200);
    push(&W.key, 100);
    for (int k = 0; k < 40 && !fails; k++) { sim_run(100); CHECK(fsm_state() == ST_MANUAL, "%.1f s durunca: %s", i * 0.2, fsm_state_name()); }
    push(&W.key, 100); sim_run(8000);
  }
}

static void flash_store(void)
{
  sim_init();
  curve_t c;
  curve_default(&c);
  for (int i = 0; i < 2048; i++) { c.start_pm = (uint16_t)(100 + i % 500); CHECK(curve_save(&c), "kayit %d", i); if (fails) return; }
  CHECK(!curve_save(&c), "dolu sektore yazdi");
  c = *curve();
  curve_init();                                 /* açılışta bir kez siler, son kayıt korunur */
  CHECK(sim_erases == 1 && memcmp(curve(), &c, sizeof c) == 0, "silme %d", sim_erases);
  c.start_pm = 222; curve_save(&c);
  c.start_pm = 333; curve_save(&c);
  sim_flash[16 * 2 + 1] &= 0xFFFF0000u;         /* son kayıt bozuk: bir önceki geçerli */
  curve_init();
  CHECK(curve()->start_pm == 222, "bozuk kayittan sonra %u", curve()->start_pm);
  for (unsigned i = 0; i < 2048 * 16; i++) sim_flash[i] = 0x12345678u + i;   /* sektörde yabancı veri */
  curve_init();
  CHECK(sim_erases == 2 && !curve()->learned && curve()->start_pm == 130, "yabanci veri: %u", curve()->start_pm);
}

/* ---- Arıza nedeni ---- */
static void names_the_cause(uint16_t ina)
{
  boot_ina = ina; boot();
  CHECK(power_ok(), "modul %u taninmadi", ina);
  manual(1500, 8);
  NEAR(power_mv(), 12100, 60, "gerilim");
  NEAR(power_ma(), sim_fan_ma(), 2, "akim");
  DIAG(DIAG_OK);

  W.tach_open = 1;
  uint16_t low = 1000;                          /* takılınca duty düşmeden %100'e çıkar */
  double t0 = sim_us;
  while (fsm_state() != ST_FAULT && sim_us - t0 < 5e6) { sim_run(20); if (fan_permille() < low) low = fan_permille(); }
  CHECK(low > 600, "takilma aninda duty %u", low);
  double s = (sim_us - t0) / 1e6 + WAIT(diag_code() == DIAG_TACH, 15);
  sim_run(300);
  STATE(ST_FAULT); DIAG(DIAG_TACH); SCREEN(1, "ERR: TACH WIRE");
  printf("       INA%u: TACH WIRE %.1f s", ina, s);
  CHECK(s < 6, "tach nedeni %.1f s", s);
  W.tach_open = 0; sim_run(5000); STATE(ST_AUTO); DIAG(DIAG_OK);

  manual(1500, 8);
  W.fan_unplugged = 1;
  s = WAIT(diag_code() == DIAG_NO_FAN, 15);
  sim_run(300);
  DIAG(DIAG_NO_FAN); SCREEN(1, "ERR: NO FAN");
  printf(", NO FAN %.1f s", s);
  CHECK(s < 6, "fan yok %.1f s", s);
  sim_run(20000); DIAG(DIAG_NO_FAN);
  W.fan_unplugged = 0; sim_run(5000); DIAG(DIAG_OK);

  manual(1500, 8);
  W.fan_power = 0;
  s = WAIT(diag_code() == DIAG_NO_12V, 15);
  sim_run(4000);
  STATE(ST_FAULT); DIAG(DIAG_NO_12V); SCREEN(1, "ERR: NO 12V");
  printf(", NO 12V %.1f s", s);
  CHECK(s < 3, "12 V yok %.1f s", s);
  W.fan_power = 1; sim_run(5000); DIAG(DIAG_OK);

  manual(1500, 8);
  W.rotor_blocked = 1;
  s = WAIT(diag_code() == DIAG_JAMMED, 20);
  printf(", JAMMED %.1f s\n", s);
  CHECK(s < 12, "sikisma %.1f s", s);
  for (int i = 0; i < 300; i++) { sim_run(100); CHECK(diag_code() == DIAG_JAMMED, "%.1f s sonra %s", i / 10.0, diag_name()); if (fails) return; }
  W.rotor_blocked = 0; sim_run(5000); DIAG(DIAG_OK);
}
static void cause_with_ina219(void)  { names_the_cause(219); }
static void cause_with_ina226(void)  { names_the_cause(226); }
static void cause_with_ina3221(void) { names_the_cause(3221); }

static void module_details(void)
{
  boot(); W.ina_reversed = 1; manual(1500, 8);
  NEAR(power_ma(), sim_fan_ma(), 2, "ters bagli modulde akim");
  W.ina = 0; sim_run(2000);                     /* modül çıktı: sistem sürer */
  CHECK(!power_ok(), "modul hala var");
  STATE(ST_MANUAL); DIAG(DIAG_OK);
  W.tach_open = 1; sim_run(8000);
  DIAG(DIAG_FAN); SCREEN(1, "ERR: FAN");
  W.tach_open = 0; W.ina = 219; sim_run(7000);
  CHECK(power_ok(), "modul geri gelince taninmadi");
}

static void jammed_fan_with_low_idle_current(void)   /* kalkma denemeleri arasında akım sıfıra inen fan */
{
  boot(); W.idle_ma = 0.4; manual(1500, 8);
  W.rotor_blocked = 1;
  double s = WAIT(diag_code() == DIAG_JAMMED, 20);
  CHECK(s < 12, "%.1f s", s);
  for (int i = 0; i < 300 && !fails; i++) { sim_run(100); CHECK(diag_code() == DIAG_JAMMED, "%.1f s sonra %s", i / 10.0, diag_name()); }
}

static void adapter_missing_while_cold(void)    /* fan gerekmeden önce haber verir */
{
  boot_temp = 24; boot(); STATE(ST_STANDBY);
  W.fan_power = 0; sim_run(1500);
  STATE(ST_STANDBY); DIAG(DIAG_NO_12V);
  CHECK(alarm_is_active(), "uyari calmiyor");
  push(&W.key, 100);
  CHECK(!alarm_is_active() && fsm_state() == ST_STANDBY, "topuz susturmadi");
  W.fan_power = 1; sim_run(1500); DIAG(DIAG_OK);
}

/* ---- Hava yolu ---- */
static double block_air(double rpm, double ma, double limit)
{
  W.air_rpm = rpm; W.air_ma = ma;
  return WAIT(diag_code() == DIAG_AIRFLOW, limit);
}

static void airflow_warning(void)
{
  boot(); manual(1500, 3); learn_now(); fsm_set_rpm(1500); sim_run(12000);
  DIAG(DIAG_OK);
  CHECK(diag_airflow()->steady, "hiz oturmadi");
  NEAR(diag_airflow()->duty_dev, 0, 0.6, "acikken duty farki");
  NEAR(diag_airflow()->ma_dev, 0, 3, "acikken akim farki");

  static const double cases[][2] = { { 0.93, 1.0 }, { 1.08, 1.0 }, { 1.0, 1.25 }, { 1.0, 0.75 } };
  for (int i = 0; i < 4; i++) {
    double s = block_air(cases[i][0], cases[i][1], 30);
    CHECK(s < 12, "hiz x%.2f akim x%.2f: %.1f s", cases[i][0], cases[i][1], s);
    STATE(ST_MANUAL);                           /* yalnız uyarı: fan ayarlanan hızda sürer */
    CHECK(alarm_is_active(), "alarm yok");
    int seen = 0;
    for (int k = 0; k < 25; k++) { sim_run(100); seen |= !strncmp(sim_lcd(1), "! AIR BLOCKED", 13); }
    CHECK(seen, "ekranda uyari yok: [%s]", sim_lcd(1));
    printf("       hiz x%.2f, akim x%.2f: %.1f s'de uyari (duty %+.1f puan, akim %+.0f%%)\n",
           cases[i][0], cases[i][1], s, diag_airflow()->duty_dev, diag_airflow()->ma_dev);
    W.air_rpm = W.air_ma = 1;
    s = WAIT(diag_code() == DIAG_OK, 30);
    CHECK(s < 12, "acilinca %.1f s'de kalkti", s);
    sim_run(6000);
  }
  CHECK(block_air(0.98, 1.05, 30) > 29, "kucuk sapmada uyari verdi");
  CHECK(n_health > 100 && (health[9] & 3) == 3, "health bayragi %02x", health[9]);
  NEAR(i16(health + 14) / 100.0, diag_airflow()->duty_dev, 0.3, "PC'ye giden duty farki");
}

static void no_false_airflow_warning(void)      /* sıcaklık gezerken, basamaklarda, gürültüde */
{
  boot(); learn_now();
  W.noise_mv = 4;
  for (int i = 0; i < 6000; i++) {
    W.temp_c = 36 + 7 * sin(i / 150.0);
    if (i % 1500 == 700) push(&W.key, 100);
    if (fsm_state() == ST_MANUAL && i % 200 == 0) fsm_set_rpm(500 + (i * 7) % 1200 / 50 * 50);
    sim_run(100);
    CHECK(diag_code() == DIAG_OK && fsm_faults() == 0, "%d. saniye: %s", i / 10, diag_name());
    if (fails) return;
  }
}

static void short_disturbance_is_ignored(void)  /* fanın önünden el geçti */
{
  boot(); manual(1500, 3); learn_now(); fsm_set_rpm(1500); sim_run(12000);
  for (int i = 0; i < 6 && !fails; i++) {
    W.air_ma = 1.3;                             /* akım hemen değişir: en hızlı uyarı yolu */
    for (int k = 0; k < 20; k++) { sim_run(100); CHECK(diag_code() == DIAG_OK, "%.1f s'lik etkide uyardi", k / 10.0); }
    W.air_ma = 1.0;
    for (int k = 0; k < 80; k++) { sim_run(100); CHECK(diag_code() == DIAG_OK, "etki bittikten %.1f s sonra uyardi", k / 10.0); }
  }
}

static void table_alone_does_not_warn(void)     /* öğrenmeden yalnız fark gösterilir */
{
  boot(); manual(1500, 10);
  CHECK(block_air(0.85, 1, 20) > 19, "ogrenmeden uyardi");
  CHECK(fabs(diag_airflow()->duty_dev) > 5, "fark %.1f", diag_airflow()->duty_dev);
}

static void airflow_limits_from_pc(void)
{
  boot(); manual(1500, 3); learn_now(); fsm_set_rpm(1500); sim_run(12000);
  uint8_t tight[4] = { 12, 0, 60, 0 }, bad[4] = { 2, 0, 60, 0 };
  CHECK(command(CMD_AIRFLOW, tight, 4) == ACK_OK && curve()->tol_duty_pm == 12 && curve()->learned, "sinir ayarlanmadi");
  CHECK(command(CMD_AIRFLOW, bad, 4) == ACK_BAD_VALUE, "cok kucuk sinir kabul edildi");
  CHECK(block_air(0.97, 1, 30) < 15, "dar sinirda uyarmadi");
  curve_init();
  CHECK(curve()->tol_duty_pm == 12 && curve()->tol_ma_pm == 60, "sinir Flash'a yazilmamis");
  uint8_t reset = 3;
  CHECK(command(CMD_LEARN, &reset, 1) == ACK_OK && !curve()->learned && curve()->tol_duty_pm == 30, "hazir tabloya donmedi");
}

/* ---- Yedek sıcaklık sensörü ---- */
static void backup_sensor(void)
{
  boot(); W.temp_c = 34; sim_run(40000);
  STATE(ST_AUTO);
  CHECK(temp_backup_ready(), "fark ogrenilmedi");
  NEAR(temp_chip_c(), 31, 0.5, "cip sicakligi");
  NEAR(temp_backup_c(), 34, 0.5, "yedek tahmin");

  W.sensor_open = 1;
  double s = WAIT(fsm_state() == ST_FAULT, 5);
  CHECK(s <= 2.0, "%.1f s", s);                 /* FR-10 aynen: alarm ve tam hız */
  sim_run(500);
  CHECK(alarm_is_active() && fan_permille() == 1000, "FR-10: alarm %u, duty %u", alarm_is_active(), fan_permille());
  sim_run(5000); STATE(ST_FAULT);               /* onay verilmeden yedeğe geçmez */

  push(&W.key, 100); sim_run(300);
  STATE(ST_AUTO); CHECK(app_backup() && !alarm_is_active(), "yedege gecmedi");
  SCREEN(0, "AUTO *34.");
  sim_run(8000);
  NEAR(sim_rpm, 820, 60, "yedekle hiz");
  W.chip_c = 36; sim_run(15000);                /* ortam 5 °C ısındı: hız da artar */
  NEAR(temp_backup_c(), 39, 0.6, "yedek tahmin"); NEAR(sim_rpm, 1220, 80, "hiz");
  CHECK((health[9] & 4) && i16(health + 6) > 3800, "PC'ye yedek bildirilmedi");

  W.chip_c = 31; W.sensor_open = 0;             /* LM35 geri takıldı: 3 s sonra ona döner */
  s = WAIT(!app_backup(), 20);
  CHECK(s >= 2.5 && s < 5, "%.1f s'de dondu", s);
  sim_run(3000); STATE(ST_AUTO); SCREEN(0, "AUTO  34.");
  CHECK(!alarm_is_active(), "alarm kaldi");
}

static void loose_wire_keeps_backup(void)       /* temassızlık: ikisi arasında gidip gelmesin */
{
  boot(); W.temp_c = 34; sim_run(20000);
  W.sensor_open = 1; sim_run(2000); push(&W.key, 100); sim_run(300);
  for (int i = 0; i < 20; i++) {
    W.sensor_open = !W.sensor_open; sim_run(1500);
    CHECK(app_backup() && fsm_state() == ST_AUTO, "%d: %s", i, fsm_state_name());
    if (fails) return;
  }
}

static void no_lm35_at_all(void)                /* LM35 hiç yok: varsayılan farkla yine çalışır */
{
  sim_init(); W.ina = 219; W.sensor_open = 1; W.chip_c = 38; sim_uart_out = pc_receive;
  if (setjmp(sim_reset_jmp)) { CHECK(0, "reset"); return; }
  app_init(); sim_run(5000);
  STATE(ST_FAULT);
  push(&W.key, 100); sim_run(6000);
  CHECK(app_backup() && !temp_backup_ready(), "yedek yok");
  STATE(ST_AUTO); NEAR(temp_backup_c(), 32, 0.6, "tahmin");
  W.chip_c = 70; sim_run(8000);
  STATE(ST_FAULT); CHECK(fsm_faults() == FAULT_OVERTEMP, "yedekle asiri sicaklik: %u", fsm_faults());
}

static void both_faults(void)                   /* sensörle birlikte fan da arızalıysa topuz yedeğe geçirmez */
{
  boot(); W.temp_c = 34; sim_run(12000);
  W.sensor_open = 1; W.tach_open = 1; sim_run(4000);
  push(&W.key, 100);
  CHECK(!app_backup() && fsm_state() == ST_FAULT, "%s", fsm_state_name());
  sim_run(200); SCREEN(1, "MUT: SENS FAN");
}

int main(void)
{
  puts("health (v1.1)");
  RUN(learns_our_fan); RUN(learns_another_fan); RUN(learns_a_slow_fan); RUN(learns_fans_that_never_stop); RUN(learning_can_fail); RUN(learning_stopped_at_rest); RUN(restart_while_coasting); RUN(flash_store);
  RUN(cause_with_ina219); RUN(cause_with_ina226); RUN(cause_with_ina3221); RUN(module_details); RUN(jammed_fan_with_low_idle_current); RUN(adapter_missing_while_cold);
  RUN(airflow_warning); RUN(no_false_airflow_warning); RUN(short_disturbance_is_ignored); RUN(table_alone_does_not_warn); RUN(airflow_limits_from_pc);
  RUN(backup_sensor); RUN(loose_wire_keeps_backup); RUN(no_lm35_at_all); RUN(both_faults);
  return total_failed;
}
#endif
