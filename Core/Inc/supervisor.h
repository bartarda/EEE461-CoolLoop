#ifndef SUPERVISOR_H
#define SUPERVISOR_H

#include "main.h"

/* Her görev çalışınca kendi bitini verir; watchdog yalnız hepsi gelince yenilenir */
#define SUP_CONTROL   0x01u
#define SUP_UI        0x02u
#define SUP_ALARM     0x04u
#define SUP_LCD       0x08u
#define SUP_ALL       0x0Fu

#define RESET_OTHER     0u
#define RESET_POWER_ON  1u             /* besleme yeni verildi */
#define RESET_BUTTON    2u             /* siyah RESET butonu ya da ST-LINK */
#define RESET_SOFTWARE  3u
#define RESET_WATCHDOG  4u

void        sup_init(void);            /* reset sebebini oku, watchdog'u başlat (~1 s) */
void        sup_checkin(uint8_t task);
void        sup_end_of_loop(void);     /* her turun sonunda: watchdog + Sleep */
uint8_t     sup_reset_cause(void);
const char *sup_reset_name(void);
void        sup_stats(uint16_t *cpu_permille, uint16_t *loop_max_us);  /* okur ve sıfırlar */

#endif
