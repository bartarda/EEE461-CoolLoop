#ifndef APP_H
#define APP_H

#include <stdint.h>

void app_init(void);
void app_loop(void);

/* Tanı paketi için */
uint8_t  app_lcd_ok(void);             /* 1 = ekran cevap veriyor */
uint8_t  app_lcd_frames(void);         /* son okumadan beri kaç kez yenilendi */
uint8_t  app_backup(void);             /* 1 = sıcaklık işlemcinin iç sensöründen */
uint8_t  app_learn(uint8_t on);        /* fanı öğrenmeyi başlat / durdur; 0 = şu an olmaz */
uint32_t app_ui_latency_us(void);      /* son okumadan beri en uzun girdi -> ekran süresi; 0 = girdi yok */

#endif
