#ifndef STM32F411xE      /* yalnız bilgisayarda derlenir; CubeIDE kart derlemesinde bu dosyayı boş görür */
/* LCD sürücüsü: HD44780 modelinin ekranında ne yazdığına bakılır (FR-8) */
#include "check.h"
#include "sim.h"
#include "i2c.h"
#include "lcd.h"
#include <string.h>

#define SCREEN(row, text) CHECK(strcmp(sim_lcd(row), text) == 0, "satir %d: [%s]", row, sim_lcd(row))

static void writes_text(void)
{
  sim_init();
  CHECK(lcd_init(&hi2c1, 0x27), "baslatilamadi");
  SCREEN(0, "                ");
  lcd_show(0, "AUTO  31.2/30.0C");
  lcd_show(1, "1234/1250rpm 52%");
  SCREEN(0, "AUTO  31.2/30.0C");
  SCREEN(1, "1234/1250rpm 52%");
  lcd_show(1, "ERR: SENS OVT FAN");             /* 17 karakter: kesilir */
  SCREEN(1, "ERR: SENS OVT FA");
  lcd_show(1, "ERR: FAN");                      /* kısa: kalanı silinir */
  SCREEN(1, "ERR: FAN        ");
}

static void sends_only_changes(void)
{
  sim_init(); lcd_init(&hi2c1, 0x27);
  double t0 = sim_us;
  lcd_show(0, "AUTO  31.2/30.0C"); lcd_show(1, "1234/1250rpm 52%");
  double ms = (sim_us - t0) / 1000;
  CHECK(ms < 16, "tam ekran %.1f ms surdu", ms);            /* proposal sınırı 16 ms */
  uint32_t n = sim_i2c_bytes;
  lcd_show(0, "AUTO  31.2/30.0C");
  CHECK(sim_i2c_bytes == n, "degismeyen satir gonderildi");
  lcd_show(0, "AUTO  31.4/30.0C");
  CHECK(sim_i2c_bytes - n == 8, "tek karakter icin %u byte", sim_i2c_bytes - n);
  SCREEN(0, "AUTO  31.4/30.0C");
}

static void recovers_from_noise(void)
{
  sim_init(); lcd_init(&hi2c1, 0x27);
  lcd_show(0, "MANUAL     31.2C"); lcd_show(1, "1500/1500rpm 65%");
  for (int i = 0; i < 20; i++) {
    sim_lcd_scramble();
    double t0 = sim_us;
    CHECK(lcd_resync(), "esitlenemedi");
    CHECK((sim_us - t0) / 1000 < 8, "esitleme %.1f ms surdu", (sim_us - t0) / 1000);
    lcd_show(0, "MANUAL     31.2C"); lcd_show(1, "1500/1500rpm 65%");
    SCREEN(0, "MANUAL     31.2C");
    SCREEN(1, "1500/1500rpm 65%");
  }
}

static void warm_restart(void)                  /* kart resetlenir ama LCD beslemesi kesilmez */
{
  sim_init(); lcd_init(&hi2c1, 0x27); lcd_show(0, "eski yazi");
  CHECK(lcd_init(&hi2c1, 0x27), "ikinci baslatma");
  SCREEN(0, "                ");
  lcd_show(0, "yeni");
  SCREEN(0, "yeni            ");
}

static void unplugged(void)
{
  sim_init(); lcd_init(&hi2c1, 0x27); lcd_show(0, "AUTO");
  W.lcd_connected = 0;
  double t0 = sim_us;
  CHECK(!lcd_show(0, "FAULT"), "olmayan ekran tamam dedi");
  CHECK((sim_us - t0) / 1000 < 30, "%.0f ms bekledi", (sim_us - t0) / 1000);
  W.lcd_connected = 1;
  CHECK(lcd_init(&hi2c1, 0x27), "geri takilinca baslamadi");
  lcd_show(0, "FAULT");
  SCREEN(0, "FAULT           ");
}

int main(void)
{
  puts("lcd");
  RUN(writes_text); RUN(sends_only_changes); RUN(recovers_from_noise); RUN(warm_restart); RUN(unplugged);
  return total_failed;
}
#endif
