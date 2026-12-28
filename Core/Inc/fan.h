#ifndef FAN_H
#define FAN_H

#include "main.h"

void     fan_init(void);              /* PWM (%100 ile), tach ölçümü ve µs sayacı */
void     fan_set_duty(uint8_t pct);   /* 0-100; 0 = fan durur */
void     fan_set_permille(uint16_t pm);/* 0-1000; %0.1 adım, PI için */
uint8_t  fan_duty(void);              /* son verilen duty, % */
uint16_t fan_permille(void);          /* son verilen duty, binde */
uint32_t fan_rpm(void);               /* ölçülen hız; 1 s darbe gelmezse 0 */
void     fan_forget(void);            /* eski darbeleri unut: hız, yeni bir tam tur ölçülene kadar 0 */
uint32_t fan_us_since_pulse(void);    /* son tach darbesinden beri geçen süre, µs */

#endif
