#ifndef CONTROL_H
#define CONTROL_H

#include "main.h"

void     control_step(int target_rpm, uint8_t full_speed);   /* her 100 ms: PI hız kontrolü */
void     control_set_gains(float kp, float ki);
void     control_open_loop(int permille);                    /* sabit duty; -1 = PI'ye dön */
uint8_t  control_is_open_loop(void);
void     control_reset(void);                                /* fanı başka bir modül sürdükten sonra */
uint8_t  control_fan_fault(void);                            /* 1 = fan dönmesi gerekirken dönmüyor */
uint16_t control_detect_ms(void);                           /* son arızada: son darbeden algılamaya, ms */

#endif
