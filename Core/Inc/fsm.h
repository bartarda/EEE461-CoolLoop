#ifndef FSM_H
#define FSM_H

#include "main.h"

typedef enum { ST_INIT, ST_AUTO, ST_MANUAL, ST_STANDBY, ST_FAULT, ST_LEARN } fsm_state_t;

#define FAULT_SENSOR    0x01
#define FAULT_OVERTEMP  0x02
#define FAULT_FAN       0x04
#define FAULT_WARNING   0x08            /* yalnız alarm için: fan çalışır, FAULT'a geçilmez (diag.h) */

void        fsm_init(void);
void        fsm_step(float t_c, uint8_t sensor_fault, uint8_t fan_fault);  /* her 100 ms */
void        fsm_button(void);           /* encoder butonuna basıldı */
void        fsm_encoder(int delta);     /* encoder çentik değişimi */
uint8_t     fsm_set_manual(uint8_t on); /* PC komutu; 1 = kabul edildi */
uint8_t     fsm_set_rpm(int rpm);       /* PC komutu, sınır dışıysa 0 */
uint8_t     fsm_set_t_on_x2(int v);     /* PC komutu, 0.5 °C birimi (50-80), sınır dışıysa 0 */
fsm_state_t fsm_state(void);
const char *fsm_state_name(void);
uint8_t     fsm_faults(void);
int         fsm_target_rpm(void);       /* 0 = fan kapalı */
uint8_t     fsm_full_speed(void);       /* 1 = PI yok, %100 duty (açılış testi ve FAULT) */
uint8_t     fsm_learn(uint8_t on);      /* öğrenme moduna gir (1 = kabul) / çık; duty'yi learn.c verir */
int         fsm_t_on_x2(void);          /* 0.5 °C birimi: 61 = 30.5 °C */
int         fsm_manual_rpm(void);

#endif
