#ifndef STM32F411xE      /* yalnız bilgisayarda derlenir; CubeIDE kart derlemesinde bu dosyayı boş görür */
/* Sanal kart, gerçek zamanlı: PC aracı buna gerçek karta bağlanır gibi bağlanır (yalnız Linux).
     make -C tests board && tests/build/board        -> kullanacağı portu yazar
     python pc_tool/coolloop.py --port /dev/pts/N
   Klavyeden dış dünya değiştirilir: temp 35 | sensor 1 | tach 1 | block 1 | power 0 | lcd 0 |
   key 0 | blue 0 | turn 4 | noise 3 | probe 1 | reset 5 (RESET'i 5 s basılı tut) |
   ina 219 (akım modülü) | unplug 1 | chip 35 | top 3000 (başka fan) | air 0.93 1.1 (hava yolu: hız ve akım çarpanı) |
   ramp 45 0.2 (sıcaklığı 45 °C'ye saniyede 0.2 °C ile götür) */
#define _GNU_SOURCE
#include "sim.h"
#include "app.h"
#include "main.h"
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static int fd, bad_pct;                          /* bad_pct: yüzde kaç paket bozulsun */
static void to_pc(const uint8_t *p, int n)
{
  uint8_t b[256];
  memcpy(b, p, (size_t)n);
  if (bad_pct && rand() % 100 < bad_pct) b[rand() % n] ^= (uint8_t)(1 << rand() % 8);
  if (write(fd, b, (size_t)n) < 0) {}
}

/* Reset: süreç kendini yeniden başlatır, bütün static değişkenler sıfırlanır */
static void reboot(char *self, const char *why)
{
  char a[16], r[32], t[32], b[16], w[128];
  snprintf(a, sizeof a, "%d", fd);
  snprintf(r, sizeof r, "%f", sim_rpm);
  snprintf(t, sizeof t, "%f", W.temp_c);
  snprintf(b, sizeof b, "%d", bad_pct);
  snprintf(w, sizeof w, "%u %f %f %f %f", W.ina, W.fan_top, W.air_rpm, W.air_ma, W.chip_c);
  FILE *f = fopen("/tmp/coolloop_board_flash.bin", "wb");      /* Flash reset'te silinmez */
  if (f) { fwrite(sim_flash, 1, sizeof sim_flash, f); fclose(f); }
  execl("/proc/self/exe", self, b, a, why, r, t, w, (char *)NULL);
}

static double now_ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e3 + t.tv_nsec / 1e6; }

int main(int argc, char **argv)
{
  bad_pct = argc > 1 ? atoi(argv[1]) : 0;
  if (argc > 2) fd = atoi(argv[2]);
  else {
    fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    grantpt(fd); unlockpt(fd);
    int slave = open(ptsname(fd), O_RDWR | O_NOCTTY);          /* açık kalsın: PC aracı kapanınca hat düşmesin */
    struct termios t;
    tcgetattr(slave, &t); cfmakeraw(&t); tcsetattr(slave, TCSANOW, &t);
    printf("%s\n", ptsname(fd)); fflush(stdout);
  }
  fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);

  sim_init();
  sim_uart_out = to_pc;
  if (argc > 3) {
    RCC->CSR = RCC_CSR_PINRSTF | (argv[3][0] == 'w' ? RCC_CSR_IWDGRSTF : 0);
    sim_rpm = atof(argv[4]);
    W.temp_c = atof(argv[5]);
    unsigned ina = 0;
    sscanf(argv[6], "%u %lf %lf %lf %lf", &ina, &W.fan_top, &W.air_rpm, &W.air_ma, &W.chip_c);
    W.ina = (uint16_t)ina;
    FILE *f = fopen("/tmp/coolloop_board_flash.bin", "rb");
    if (f) { if (fread(sim_flash, 1, sizeof sim_flash, f) != sizeof sim_flash) memset(sim_flash, 0xFF, sizeof sim_flash); fclose(f); }
  }
  if (setjmp(sim_reset_jmp)) reboot(argv[0], "watchdog");
  app_init();

  double t0 = now_ms() - sim_us / 1000;
  char line[256];
  int n_line = 0;
  double ramp_to = W.temp_c, ramp_rate = 0, last = 0;
  for (;;) {
    double wall = now_ms() - t0;
    while (sim_us / 1000 < wall) app_loop();
    double d = ramp_rate * (wall - last) / 1000;
    last = wall;
    if (d > 0) W.temp_c = fabs(ramp_to - W.temp_c) <= d ? ramp_to : W.temp_c + (ramp_to > W.temp_c ? d : -d);

    uint8_t b[256];
    ssize_t n = read(fd, b, sizeof b);
    if (n > 0) sim_uart_in(b, (int)n);

    char c;
    while (read(0, &c, 1) == 1) {
      if (c != '\n') { if (n_line < 250) line[n_line++] = c; continue; }
      line[n_line] = 0; n_line = 0;
      char name[32] = ""; double v = 0, v2 = 0;
      sscanf(line, "%31s %lf %lf", name, &v, &v2);
      if (!strcmp(name, "temp")) { W.temp_c = v; ramp_rate = 0; }
      if (!strcmp(name, "ramp")) { ramp_to = v; ramp_rate = v2; }
      if (!strcmp(name, "probe")) W.probe = (uint8_t)v;
      if (!strcmp(name, "sensor")) W.sensor_open = v != 0;
      if (!strcmp(name, "tach")) W.tach_open = v != 0;
      if (!strcmp(name, "block")) W.rotor_blocked = v != 0;
      if (!strcmp(name, "power")) W.fan_power = v != 0;
      if (!strcmp(name, "lcd")) W.lcd_connected = v != 0;
      if (!strcmp(name, "key")) W.key = v != 0;
      if (!strcmp(name, "blue")) W.blue = v != 0;
      if (!strcmp(name, "noise")) W.noise_mv = v;
      if (!strcmp(name, "turn")) sim_turn((int)v);
      if (!strcmp(name, "ina")) W.ina = (uint16_t)v;
      if (!strcmp(name, "unplug")) W.fan_unplugged = v != 0;
      if (!strcmp(name, "chip")) W.chip_c = v;
      if (!strcmp(name, "top")) W.fan_top = v;
      if (!strcmp(name, "air")) { W.air_rpm = v; W.air_ma = v2; }
      if (!strcmp(name, "quit")) return 0;
      if (!strcmp(name, "reset")) {                            /* reset'te PWM hattı serbest: fan tam hızda */
        double target = sim_fan_speed(100, 100);
        for (int i = 0; i < v * 100; i++) { usleep(10000); sim_rpm += (target - sim_rpm) * 0.01 / W.fan_tau_s; }
        reboot(argv[0], "reset");
      }
    }
    usleep(500);
  }
}
#endif
