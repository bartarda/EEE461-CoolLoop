#ifndef LEARN_H
#define LEARN_H

#include "main.h"

/* Takılı fanı yaklaşık 1 dakikada ölçer: 8 duty'de hız ve akım, sonra durma ve kalkış duty'si.
   Sonuç Flash'a yazılır; kontrol, ileri beslemesini buradan alır. */
#define LEARN_NONE     0u
#define LEARN_OK       1u
#define LEARN_NO_FAN   2u              /* %100 duty'de bile dönmedi */
#define LEARN_NO_PWM   3u              /* hız duty ile değişmiyor (3 pinli fan ya da PWM kablosu kopuk) */
#define LEARN_STOPPED  4u              /* yarıda kesildi */

void    learn_start(void);
void    learn_stop(void);
void    learn_step(void);              /* her 100 ms; duty'yi kendisi verir */
uint8_t learn_active(void);
uint8_t learn_progress(void);          /* 0-100 */
uint8_t learn_result(void);

#endif
