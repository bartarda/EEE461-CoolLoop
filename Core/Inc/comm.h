#ifndef COMM_H
#define COMM_H

#include "main.h"

#define FW_VERSION  0x0102u            /* v1.1.1 */

void comm_init(void);
void comm_print(const char *fmt, ...); /* okunur satır, gönderilene kadar bekler (açılışta) */
void comm_poll(void);                  /* her turda: PC komutları, cevaplar, gönderme sırası */
void comm_telemetry(void);             /* her kontrol tick'inde (100 ms) */
void comm_health(void);                /* 500 ms'de bir: 12 V, akım, teşhis, yedek sensör, öğrenme */
void comm_curve(void);                 /* fan eğrisini gönder */
void comm_diag(void);                  /* 1 s'de bir: zamanlama, gürültü, hata sayaçları */

#endif
