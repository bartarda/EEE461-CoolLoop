#ifndef POWER_H
#define POWER_H

#include "main.h"

/* Fanın 12 V hattındaki gerilim ve akım. INA219, INA226 ya da INA3221 (1. kanal), I2C 0x40,
   şönt 0.1 ohm (R100). Hangisi takılıysa kendisi tanır; hiçbiri yoksa sistem onsuz çalışır. */
void    power_task(void);              /* 200 ms */
uint8_t power_ok(void);                /* 1 = modül takılı ve cevap veriyor */
float   power_mv(void);                /* fana giden gerilim, mV */
float   power_ma(void);                /* fanın çektiği akım, mA */

#endif
