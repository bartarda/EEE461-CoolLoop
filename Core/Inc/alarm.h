#ifndef ALARM_H
#define ALARM_H

#include "main.h"

void    alarm_init(void);
void    alarm_click(void);            /* kısa tık sesi (50 ms) */
void    alarm_set(uint8_t faults);    /* fsm_faults() değeri; 0 = arıza yok */
void    alarm_mute(void);             /* çalan alarmı sustur */
uint8_t alarm_is_active(void);        /* 1 = alarm çalıyor (susturulmamış arıza var) */
void    alarm_task(void);             /* scheduler: 50 ms'de bir */

#endif
