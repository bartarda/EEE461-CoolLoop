#ifndef FAN_H
#define FAN_H

#include "main.h"

void     fan_init(void);              /* PWM'i %0 ile, tach ölçümünü başlat */
void     fan_set_duty(uint8_t pct);   /* 0-100; 0 = fan durur */
uint8_t  fan_duty(void);              /* son verilen duty, % */
uint32_t fan_rpm(void);               /* ölçülen hız; 1 s darbe gelmezse 0 */

#endif
