#ifndef STM32F411xE      /* yalnız bilgisayarda derlenir; CubeIDE kart derlemesinde bu dosyayı boş görür */
/* Bütün firmware sanal kartta: demo akışı, arızalar, ekran, watchdog, uzun çalışma */
#include "check.h"
#include "sim.h"
#include "app.h"
#include "comm.h"
#include "control.h"
#include "fan.h"
#include "fsm.h"
#include "probe.h"
#include "proto.h"
#include "supervisor.h"
#include "temp.h"
#include <math.h>
#include <string.h>

#define SCREEN(row, text) CHECK(strncmp(sim_lcd(row), text, strlen(text)) == 0, "satir %d: [%s]", row, sim_lcd(row))
#define STATE(s) CHECK(fsm_state() == (s), "durum %s, beklenen " #s, fsm_state_name())

/* ---- PC tarafı: gelen paketleri çözer ---- */
static uint8_t rx[512];
static int     rx_len, frames, telemetry, diags, lost, last_seq = -1;
static uint8_t ack[3], diag[32], tele[16], probe[20];
static int     n_ack, n_probe, ui_worst, loop_worst;       /* tanı paketlerindeki en büyükler */

static void pc_receive(const uint8_t *p, int n)
{
  while (n--) {
    if (rx_len < (int)sizeof rx) rx[rx_len++] = *p++;
    while (rx_len) {
      int len = rx_len > 1 ? rx[1] : 0;
      if (rx[0] != 0xA5 || len > 32) { memmove(rx, rx + 1, (size_t)--rx_len); continue; }
      if (rx_len < 2 || rx_len < len + 6) break;
      CHECK(proto_crc16(rx + 1, (uint32_t)len + 3) == (rx[len + 4] | rx[len + 5] << 8), "karttan bozuk paket");
      if (last_seq >= 0) lost += (rx[3] - last_seq - 1) & 0xFF;
      last_seq = rx[3]; frames++;
      if (rx[2] == MSG_TELEMETRY) { telemetry++; memcpy(tele, rx + 4, 14); }
      if (rx[2] == MSG_DIAG) {
        diags++; memcpy(diag, rx + 4, 30);
        int ui = diag[16] | diag[17] << 8, loop = diag[12] | diag[13] << 8;
        if (ui > ui_worst) ui_worst = ui;
        if (diags > 1 && loop > loop_worst) loop_worst = loop;      /* ilk pakette LCD'nin açılışı var */
      }
      if (rx[2] == MSG_PROBE)     { n_probe++; memcpy(probe, rx + 4, 20); }
      if (rx[2] == MSG_ACK)       { n_ack++; memcpy(ack, rx + 4, 3); }
      memmove(rx, rx + len + 6, (size_t)(rx_len -= len + 6));
    }
  }
}
static uint32_t u16(const uint8_t *p) { return (uint32_t)(p[0] | p[1] << 8); }
static uint32_t u32(const uint8_t *p) { return u16(p) | u16(p + 2) << 16; }

static int command(uint8_t type, const void *data, uint8_t len)       /* ACK sonucu, cevap yoksa -1 */
{
  static uint8_t seq;
  uint8_t b[16] = { 0xA5, len, type, ++seq };
  memcpy(b + 4, data, len);
  uint16_t c = proto_crc16(b + 1, len + 3u);
  b[4 + len] = (uint8_t)c; b[5 + len] = (uint8_t)(c >> 8);
  int before = n_ack;
  sim_uart_in(b, len + 6);
  sim_run(20);
  return n_ack == before + 1 && ack[0] == type && ack[1] == seq ? ack[2] : -1;
}

static uint8_t boot_power = 1;
static void boot(void)
{
  sim_init();
  W.fan_power = boot_power;
  sim_uart_out = pc_receive;
  if (setjmp(sim_reset_jmp)) { CHECK(0, "watchdog beklenmedik reset yapti, t = %.1f s", sim_us / 1e6); fflush(stdout); _exit(1); }
  app_init();
}
static void boot_without_12v(void) { boot_power = 0; boot(); }
static void press(uint8_t *pin) { *pin = 0; sim_run(100); *pin = 1; sim_run(100); }

/* ---- Testler ---- */
static void demo_sequence(void)
{
  boot();
  sim_run(2000);
  STATE(ST_INIT);
  SCREEN(0, "CoolLoop  EEE461");
  SCREEN(1, "Fan test ");
  CHECK(fan_permille() == 1000 && sim_rpm > 1500, "acilis testi: %.0f rpm", sim_rpm);
  sim_run(12000);
  STATE(ST_STANDBY);
  CHECK(sim_rpm < 20, "24 C'de fan donuyor: %.0f", sim_rpm);
  SCREEN(0, "STBY  24.0/30.0C");
  SCREEN(1, "FAN OFF     0rpm");

  double start = -1;                            /* 0.2 °C/s ısıt, fan eğrisini izle */
  for (W.temp_c = 24; W.temp_c < 47; W.temp_c += 0.02) {
    sim_run(100);
    if (start < 0 && fsm_state() == ST_AUTO) start = W.temp_c;
  }
  NEAR(start, 30, 0.5, "fanin basladigi sicaklik");
  double t[] = { 31, 34, 37.5, 41, 44 };
  for (int i = 0; i < 5; i++) {
    W.temp_c = t[i];
    sim_run(20000);
    double want = 500 + 80 * (t[i] - 30);
    CHECK(fabs(sim_rpm - want) / want < 0.03, "%.1f C: %.0f rpm, egri %.0f", t[i], sim_rpm, want);
  }
  char line[17];
  snprintf(line, sizeof line, "AUTO  44.0/30.0C"); SCREEN(0, line);
  snprintf(line, sizeof line, "%4u/%4d", (unsigned)fan_rpm(), fsm_target_rpm()); SCREEN(1, line);

  for (; W.temp_c > 27.5; W.temp_c -= 0.02) sim_run(100);
  sim_run(10000);
  STATE(ST_STANDBY);
  CHECK(sim_rpm < 20, "sogudu ama fan donuyor");
}

static void encoder_and_button(void)            /* FR-8, NFR-2 */
{
  boot(); sim_run(10000);
  for (int i = 0; i < 12; i++) {                /* çentikler: +0.5 °C, araya titreşim */
    sim_turn(1); sim_run(7); sim_turn(-1); sim_run(3); sim_turn(4); sim_run(90);
    CHECK(fsm_t_on_x2() == 61 + i, "%d. centikte T_on %d", i + 1, fsm_t_on_x2());
  }
  SCREEN(0, "STBY  24.0/36.0C");
  for (int k = -2; k <= 2; k++) {               /* çentikte bir iki sayım oynama değeri değiştirmez */
    sim_turn(k); sim_run(60); CHECK(fsm_t_on_x2() == 72, "%d sayim kaymada T_on %d", k, fsm_t_on_x2()); sim_turn(-k); sim_run(60);
  }
  for (int i = 0; i < 12; i++) { sim_turn(-4); sim_run(60); }
  CHECK(fsm_t_on_x2() == 60, "12 centik geri: %d", fsm_t_on_x2());

  for (int i = 0; i < 10; i++) {                /* basış anları görevlere göre kayık */
    sim_run(13 + 7 * i);
    double t0 = sim_us;
    const char *want = i % 2 ? "STBY" : "MANUAL";
    W.key = 0; sim_run(3); W.key = 1; sim_run(2); W.key = 0;
    while (strncmp(sim_lcd(0), want, 4) != 0 && sim_us - t0 < 1e6) sim_run(1);
    CHECK(sim_us - t0 <= 100000, "basis %d ekranda %.0f ms sonra goruldu", i, (sim_us - t0) / 1000);
    sim_run(150); W.key = 1; sim_run(150);
    if (i % 2) STATE(ST_STANDBY); else STATE(ST_MANUAL);
  }
  sim_run(1000);
  CHECK(ui_worst > 0 && ui_worst <= 1000, "girdi -> ekran en cok %.1f ms", ui_worst / 10.0);
  printf("       girdi -> ekran en cok %.1f ms (sinir 100), ana dongude en uzun is %.1f ms\n", ui_worst / 10.0, loop_worst / 1000.0);

  press(&W.key);
  STATE(ST_MANUAL);
  int before = fsm_manual_rpm();
  sim_turn(40); sim_run(300);
  CHECK(fsm_manual_rpm() == before + 500, "10 centik: %d -> %d rpm", before, fsm_manual_rpm());
  SCREEN(0, "MANUAL     24.0C");
  sim_turn(4000); sim_run(300);  CHECK(fsm_manual_rpm() == 1700, "ust sinir %d", fsm_manual_rpm());
  sim_turn(-4000); sim_run(300); CHECK(fsm_manual_rpm() == 500, "alt sinir %d", fsm_manual_rpm());
  press(&W.blue); CHECK(fsm_manual_rpm() == 1500, "B1: %d", fsm_manual_rpm());
  press(&W.blue); CHECK(fsm_manual_rpm() == 600, "B1: %d", fsm_manual_rpm());
  fsm_set_rpm(1234); press(&W.blue); CHECK(fsm_manual_rpm() == 1500, "1234'ten sonra B1: %d", fsm_manual_rpm());
}

static void fan_fault(void)                     /* FR-7 */
{
  boot(); W.temp_c = 36; sim_run(20000);
  STATE(ST_AUTO);
  W.tach_open = 1;
  double t0 = sim_us;
  while (fsm_state() != ST_FAULT && sim_us - t0 < 5e6) sim_run(10);
  CHECK((sim_us - t0) / 1e6 <= 2.0, "%.2f s'de algilandi", (sim_us - t0) / 1e6);
  sim_run(1500);
  CHECK(fan_permille() == 1000, "duty %u", fan_permille());
  SCREEN(0, "FAULT      36.0C");
  SCREEN(1, "ERR: FAN");
  int on = 0;
  for (int i = 0; i < 1000; i++) { sim_run(10); on += sim_buzzer_on; }
  CHECK(on > 150 && on < 250, "buzzer 10 s'nin %d0 ms'sinde actik", on);   /* 200 ms öt, 800 ms sus */
  press(&W.key);
  SCREEN(1, "MUT: FAN");
  on = 0;
  for (int i = 0; i < 300; i++) { sim_run(10); on += sim_buzzer_on; }
  CHECK(on == 0, "susturuldu ama otuyor");
  CHECK(control_detect_ms() >= 1000 && control_detect_ms() < 1200, "bildirilen algilama %u ms", control_detect_ms());
  W.tach_open = 0;
  t0 = sim_us;
  while (fsm_state() == ST_FAULT && sim_us - t0 < 9e6) sim_run(10);
  CHECK((sim_us - t0) / 1e6 <= 5.0, "%.2f s'de duzeldi", (sim_us - t0) / 1e6);
  sim_run(15000);
  CHECK(fabs(sim_rpm - 980) < 30, "ariza sonrasi hiz %.0f", sim_rpm);
}

static void no_12v_at_power_up(void)
{
  boot_without_12v(); sim_run(4000);
  STATE(ST_FAULT);
  SCREEN(1, "ERR: FAN");
  W.fan_power = 1; sim_run(3000);   /* kalkış + 1.2 s kesintisiz darbe; FR-7 sınırı 5 s */
  CHECK(fsm_state() != ST_FAULT, "adaptor takilinca duzelmedi");
}

static void sensor_and_over_temperature(void)   /* FR-10 */
{
  boot(); sim_run(10000);
  W.sensor_open = 1;
  double t0 = sim_us;
  while (fsm_state() != ST_FAULT && sim_us - t0 < 5e6) sim_run(10);
  CHECK((sim_us - t0) / 1e6 <= 2.0, "kopuk sensor %.2f s'de", (sim_us - t0) / 1e6);
  int err = 0, push_text = 0;                   /* ekranda sirayla: hata ve ne yapilacagi */
  for (int i = 0; i < 30; i++) { sim_run(100); err |= !strncmp(sim_lcd(1), "ERR: SENS", 9); push_text |= !strncmp(sim_lcd(1), "PUSH = BACKUP", 13); }
  CHECK(err && push_text, "ekran: hata %d, yonerge %d", err, push_text);
  CHECK(fan_permille() == 1000, "duty %u", fan_permille());
  W.sensor_open = 0;
  t0 = sim_us;
  while (fsm_state() == ST_FAULT && sim_us - t0 < 9e6) sim_run(10);
  CHECK((sim_us - t0) / 1e6 <= 5.0, "sensor geri gelince %.2f s'de duzeldi", (sim_us - t0) / 1e6);

  for (W.temp_c = 50; W.temp_c < 60; W.temp_c += 0.05) sim_run(100);
  W.temp_c = 61; t0 = sim_us;
  while (fsm_state() != ST_FAULT && sim_us - t0 < 5e6) sim_run(10);
  CHECK((sim_us - t0) / 1e6 <= 1.0, "asiri sicaklik %.2f s'de", (sim_us - t0) / 1e6);
  sim_run(300);
  SCREEN(1, "ERR: OVT");
  W.temp_c = 59; sim_run(5000); STATE(ST_FAULT);
  W.temp_c = 57; sim_run(5000); STATE(ST_AUTO);
}

static void lcd_unplugged_and_noise(void)
{
  boot(); sim_run(8000);
  W.lcd_connected = 0; sim_run(20000);          /* watchdog tetiklenmemeli, kontrol sürmeli */
  CHECK(!app_lcd_ok() && temp_missed() == 0, "kacan tick %u", temp_missed());
  CHECK(tele[5] & 0x04, "telemetride ekran arizasi yok");
  W.lcd_connected = 1; sim_run(2000);
  SCREEN(0, "STBY  24.0/30.0C");
  sim_lcd_scramble(); sim_run(11000);
  SCREEN(0, "STBY  24.0/30.0C");
  SCREEN(1, "FAN OFF     0rpm");
}

static void pc_commands(void)                   /* FR-9 */
{
  boot(); sim_run(8000);
  CHECK(command(CMD_SET_RPM, "\x84\x03", 2) == ACK_BAD_STATE, "AUTO'da rpm");
  CHECK(command(CMD_SET_MODE, "\x01", 1) == ACK_OK, "MANUAL");
  CHECK(command(CMD_SET_RPM, "\x84\x03", 2) == ACK_OK && fsm_manual_rpm() == 900, "900 rpm");
  CHECK(command(CMD_SET_RPM, "\xB8\x0B", 2) == ACK_BAD_VALUE, "3000 rpm");
  CHECK(command(CMD_SET_TON, "\x31\x01", 2) == ACK_OK && fsm_t_on_x2() == 61, "T_on 30.5");
  CHECK(command(CMD_SET_TON, "\x2D\x01", 2) == ACK_BAD_VALUE, "T_on 30.1");
  CHECK(command(CMD_SET_TON, "\xF4\x01", 2) == ACK_BAD_VALUE, "T_on 50");
  CHECK(command(CMD_SET_GAINS, "\x64\x00\x32\x00", 4) == ACK_OK, "kazanc");
  CHECK(command(CMD_SET_GAINS, "\x64\x00", 2) == ACK_BAD_LENGTH, "eksik kazanc");
  CHECK(command(0x33, "", 0) == ACK_UNKNOWN, "bilinmeyen komut");
  CHECK(command(CMD_OPEN_LOOP, "\xF4\x01", 2) == ACK_OK, "sabit duty");
  sim_run(5000);
  CHECK(fan_permille() == 500 && (tele[5] & 0x08), "duty %u", fan_permille());
  CHECK(strcmp(sim_lcd(1) + 4, "rpm duty 50%") == 0, "satir 1: [%s]", sim_lcd(1));
  sim_turn(4); sim_run(200);
  CHECK(!control_is_open_loop(), "topuz sabit duty'yi iptal etmedi");
  command(CMD_OPEN_LOOP, "\xF4\x01", 2);
  CHECK(command(CMD_SET_MODE, "", 1) == ACK_OK, "AUTO");
  sim_run(300);
  CHECK(!control_is_open_loop() && fsm_state() == ST_STANDBY, "AUTO'ya donmedi");

  uint8_t bad[] = { 0xA5, 1, CMD_SET_MODE, 1, 1, 0, 0 };     /* CRC yanlış */
  int before = n_ack;
  uint16_t rejected = proto_rejected();
  sim_uart_in(bad, sizeof bad); sim_run(100);
  CHECK(n_ack == before && proto_rejected() == rejected + 1 && fsm_state() == ST_STANDBY, "bozuk komut islendi");
}

static void diagnostics(void)
{
  boot(); W.noise_mv = 2; sim_run(12000);
  CHECK(diags >= 10, "%d tani paketi", diags);
  CHECK(u32(diag) >= 105 && u16(diag + 4) == 0, "tick %u, kacan %u", u32(diag), u16(diag + 4));
  CHECK(diag[6] == RESET_POWER_ON, "reset sebebi %u", diag[6]);
  CHECK(diag[7] == 5, "ekran saniyede %u kez", diag[7]);
  CHECK((int16_t)u16(diag + 8) == 0 && (int16_t)u16(diag + 10) == 0, "periyot farki");
  CHECK(loop_worst < 16000, "en uzun tur %d us", loop_worst);
  CHECK(u16(diag + 14) < 200, "islemci yuku binde %u", u16(diag + 14));
  NEAR(u16(diag + 18), 2400, 10, "A0, 0.1 mV");
  CHECK(u16(diag + 28) == FW_VERSION, "surum");
}

static void measurement_probe(void)             /* 25 kHz, %50: periyot 3360, 1'de 1680 tick */
{
  boot(); sim_run(5000);
  CHECK(command(CMD_PROBE, "\x02\x64\x00", 3) == ACK_OK, "olcum baslamadi");
  CHECK(command(CMD_PROBE, "\x02\x64\x00", 3) == ACK_BAD_VALUE, "ustuste iki olcum basladi");
  TIM5->CCR2 = 12345; TIM5->CCR1 = 5; TIM5_IRQHandler(); TIM5_IRQHandler();   /* ilk iki kenar atılır */
  for (int i = 0; i < 100; i++) { TIM5->CCR2 = 3360 + i % 3 - 1; TIM5->CCR1 = 1680; TIM5_IRQHandler(); }
  sim_run(200);
  CHECK(n_probe == 1 && u32(probe) == 100 && u32(probe + 8) == 3359 && u32(probe + 12) == 3361, "n %u, %u-%u", u32(probe), u32(probe + 8), u32(probe + 12));
  NEAR(u32(probe + 4) / 100.0, 3360, 0.1, "ortalama periyot");
  CHECK(u32(probe + 16) == 168000, "1'de kalma %u", u32(probe + 16));
  CHECK(command(CMD_PROBE, "\x02\x64\x00", 3) == ACK_OK, "ikinci olcum");
  sim_run(300);
  CHECK(n_probe == 2 && u32(probe) == 0 && u32(probe + 8) == 0, "bos uc: n %u", u32(probe));
}

static void watchdog_resets_a_hang(void)        /* NFR-7 */
{
  sim_init(); W.wdg_timeout_ms = 1880; sim_uart_out = pc_receive;    /* LSI'nın en yavaş hâli */
  static double t0;
  if (setjmp(sim_reset_jmp)) {
    double s = (sim_us - t0) / 1e6;
    CHECK(s < 2.1, "reset %.2f s sonra geldi", s);
    CHECK(n_ack == 1 && ack[2] == ACK_OK, "kilitlenmeden once ACK gitmedi");
    CHECK(s + 0.4 + 3.0 <= 6.0, "toparlanma %.1f s", s + 3.4);       /* açılış + 3 s fan testi */
    return;
  }
  app_init(); sim_run(5000);
  t0 = sim_us;
  command(CMD_TEST_HANG, "", 0);
  sim_run(10000);
  CHECK(0, "kilitlenme komutu ise yaramadi");
}

static void control_tick_lost(void)             /* ADC durursa da watchdog resetlemeli */
{
  sim_init();
  static double t0;
  if (setjmp(sim_reset_jmp)) { CHECK((sim_us - t0) / 1e6 < 1.5, "%.2f s", (sim_us - t0) / 1e6); return; }
  app_init(); sim_run(3000);
  t0 = sim_us;
  sim_stop_adc();
  sim_run(5000);
  CHECK(0, "ADC durdu, watchdog fark etmedi");
}

static void reset_cause_reported(void)
{
  sim_init(); sim_uart_out = pc_receive;
  RCC->CSR = RCC_CSR_IWDGRSTF | RCC_CSR_PINRSTF;
  if (setjmp(sim_reset_jmp)) { CHECK(0, "reset"); return; }
  app_init(); sim_run(2000);
  CHECK(sup_reset_cause() == RESET_WATCHDOG && diag[6] == RESET_WATCHDOG && (tele[5] & 0x10), "sebep %u", diag[6]);
}

static void thirty_minutes(void)                /* NFR-1, NFR-8 */
{
  boot(); W.temp_c = 36; W.noise_mv = 3;
  for (int m = 0; m < 30; m++) { sim_run(60000); W.temp_c = 34 + m % 5; }
  CHECK(temp_ticks() >= 17995 && temp_missed() == 0, "tick %u, kacan %u", temp_ticks(), temp_missed());
  CHECK(lost == 0, "%d paket kayip", lost);
  CHECK(telemetry >= 17994, "%d telemetri", telemetry);
}

int main(void)
{
  puts("app (sanal kart)");
  RUN(demo_sequence); RUN(encoder_and_button); RUN(fan_fault); RUN(no_12v_at_power_up); RUN(sensor_and_over_temperature);
  RUN(lcd_unplugged_and_noise); RUN(pc_commands); RUN(diagnostics); RUN(measurement_probe); RUN(watchdog_resets_a_hang);
  RUN(control_tick_lost); RUN(reset_cause_reported); RUN(thirty_minutes);
  return total_failed;
}
#endif
