#ifndef PROBE_H
#define PROBE_H

#include "main.h"

/* Ölçüm girişi: A1 (PA1) ucuna takılan sinyalin periyodunu ve 1'de kalma süresini
   TIM5 ile 84 MHz çözünürlükte ölçer. Osiloskop yerine kullanılır:
   12. satır = fan PWM'i, 10. satır = tach, D4 = 100 ms işareti.
   Yalnız PC komutuyla çalışır, normal çalışmayı etkilemez. A1'e 3.3 V'tan fazlası verilmez. */
typedef struct {
  uint32_t n;                          /* ölçülen periyot sayısı */
  uint32_t sum, min, max;              /* periyot, 84 MHz tick */
  uint32_t sum_high;                   /* 1'de kalma süreleri toplamı, tick */
} probe_result_t;

uint8_t probe_start(uint8_t filter, uint16_t window_ms);   /* filter 0-15 (TIM ICxF), en çok 20 s */
uint8_t probe_done(probe_result_t *r);                     /* süre bitince bir kez 1 döner */

#endif
