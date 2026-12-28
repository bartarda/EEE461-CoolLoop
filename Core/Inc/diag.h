#ifndef DIAG_H
#define DIAG_H

#include "main.h"

/* Arıza teşhisi: 12 V gerilimi, fan akımı, hız ve duty birlikte bakılınca arızanın nedeni ayrılır.

     12 V   akım              rpm   duty/akım öğrenilenden   neden
     yok    -                 -     -                        NO 12V      adaptör
     var    0                 0     -                        NO FAN      fan takılı değil
     var    sürekli normal    0     -                        TACH WIRE   fan dönüyor, hız kablosu kopuk
     var    kesik ya da fazla 0     -                        JAMMED      fan sıkışmış
     var    normal            var   sapmış                   AIRFLOW     hava yolu tıkalı

   Akım modülü yoksa ilk dördü yalnız "FAN" olarak görünür; AIRFLOW duty'den yine anlaşılır. */
typedef enum {
  DIAG_OK, DIAG_NO_12V, DIAG_NO_FAN, DIAG_TACH, DIAG_JAMMED, DIAG_FAN, DIAG_AIRFLOW
} diag_t;

typedef struct {
  float   duty_dev;                    /* ölçülen - öğrenilen duty, puan */
  float   ma_dev;                      /* akımın öğrenilenden farkı, % */
  uint8_t steady;                      /* 1 = hız oturdu, farklar anlamlı */
} airflow_t;

void             diag_step(void);      /* her 100 ms, fsm_step'ten sonra */
diag_t           diag_code(void);
const char      *diag_name(void);      /* LCD için, en çok 9 karakter */
uint8_t          diag_warning(void);   /* 1 = fan çalışıyor ama uyarı var (AIRFLOW, NO 12V) */
const airflow_t *diag_airflow(void);

#endif
