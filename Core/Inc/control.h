#ifndef CONTROL_H
#define CONTROL_H

#include "main.h"

void    control_step(int target_rpm, uint8_t full_speed);  /* her 100 ms: PI hız kontrolü */
uint8_t control_fan_fault(void);                            /* 1 = fan dönmesi gerekirken dönmüyor */

#endif
