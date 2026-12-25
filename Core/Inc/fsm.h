#ifndef FSM_H
#define FSM_H

#include "main.h"

typedef enum { ST_INIT, ST_AUTO, ST_MANUAL, ST_STANDBY, ST_FAULT } fsm_state_t;

#define FAULT_SENSOR    0x01
#define FAULT_OVERTEMP  0x02
#define FAULT_FAN       0x04

void        fsm_init(void);
void        fsm_step(float t_c, uint8_t sensor_fault, uint8_t fan_fault);  /* her 100 ms */
void        fsm_button(void);           /* encoder butonuna basıldı */
void        fsm_encoder(int delta);     /* encoder çentik değişimi */
uint8_t     fsm_set_manual(uint8_t on); /* PC komutu; 1 = kabul edildi */
uint8_t     fsm_set_rpm(int rpm);       /* PC komutu, sınır dışıysa 0 */
uint8_t     fsm_set_t_on(int t_c);      /* PC komutu, sınır dışıysa 0 */
fsm_state_t fsm_state(void);
const char *fsm_state_name(void);
uint8_t     fsm_faults(void);
int         fsm_target_rpm(void);       /* 0 = fan kapalı */
int         fsm_t_on(void);
int         fsm_manual_rpm(void);

#endif
