#ifndef TEMP_H
#define TEMP_H

#include "main.h"

/* Son okumadan beri toplanan ölçüm kalitesi (tanı paketi için) */
typedef struct {
  uint32_t period_min, period_max;   /* iki kontrol tick'i arası, µs */
  float    input_mv;                 /* A0'daki gerilim, ortalama */
  float    ripple_mv;                /* 100 ms içindeki en büyük tepe-tepe oynama */
  float    spread_c;                 /* 100 ms'lik ortalamaların tepe-tepesi, °C */
} temp_stats_t;

void     temp_start(void);             /* ADC + DMA + TIM3 */
uint8_t  temp_tick_pending(void);      /* her 100 ms'de bir kez 1 döner */
float    temp_raw_c(void);             /* son 100 örneğin ortalaması */
float    temp_filt_c(void);            /* süzülmüş sıcaklık */
float    temp_vdda_mv(void);
uint8_t  temp_sensor_fault(void);
uint32_t temp_ticks(void);             /* açılıştan beri üretilen tick */
uint32_t temp_missed(void);            /* ana döngünün kaçırdığı tick */
void     temp_stats(temp_stats_t *s);  /* okur ve sıfırlar */

/* Yedek sensör: işlemcinin içindeki sıcaklık sensörü. Çip ortamdan sıcaktır; aradaki fark,
   LM35 sağlamken sürekli öğrenilir, LM35 kopunca son fark kullanılır. */
float    temp_chip_c(void);            /* çipin sıcaklığı */
float    temp_backup_c(void);          /* çipten hesaplanan ortam sıcaklığı */
uint8_t  temp_backup_ready(void);      /* 1 = fark bu açılışta LM35 ile öğrenildi */

#endif
