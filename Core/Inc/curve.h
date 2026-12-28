#ifndef CURVE_H
#define CURVE_H

#include "main.h"

/* Fanın kimliği: her duty'de kaç rpm döndüğü ve kaç mA çektiği. Öğrenme modu (learn.c)
   ölçer ve Flash'a yazar. Kayıt yoksa 25.12.2026'da elle ölçülen tablo kullanılır. */
#define CURVE_N  8u
extern const uint8_t curve_point[CURVE_N];   /* ölçülen duty'ler: 15 20 30 40 50 60 80 100 % */

typedef struct {
  uint16_t rpm[CURVE_N];         /* 0 = fan bu duty'de dönmüyor */
  uint16_t ma10[CURVE_N];        /* 0.1 mA; 0 = akım sensörü takılı değildi */
  uint16_t stop_pm;              /* dönen fanın durmadığı en düşük duty, binde */
  uint16_t start_pm;             /* duran fanın kalktığı en düşük duty, binde */
  uint16_t tol_duty_pm;          /* hava yolu uyarısı: duty bu kadar saparsa, binde (30 = 3 puan) */
  uint16_t tol_ma_pm;            /* ya da akım bu kadar saparsa, binde (120 = %12) */
  uint16_t learned;              /* 1 = takılı fanda ölçüldü, 0 = hazır tablo */
} curve_t;

void           curve_init(void);              /* Flash'taki son kaydı alır; watchdog başlamadan çağrılır */
const curve_t *curve(void);
void           curve_default(curve_t *c);
uint8_t        curve_save(const curve_t *c);  /* hemen kullanılır; 1 = Flash'a da yazıldı */
float          curve_duty(float rpm);         /* bu hız için gereken duty, % */
float          curve_ma(float rpm);           /* bu hızda beklenen akım, mA; 0 = bilinmiyor */
int            curve_rpm_min(void);
int            curve_rpm_max(void);

#endif
