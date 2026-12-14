#ifndef TEMP_H
#define TEMP_H

#include "main.h"

void    temp_start(void);         /* ADC + DMA + TIM3 tetiğini başlat */
uint8_t temp_tick_pending(void);  /* 100 ms tick geldiyse 1 döner (bayrağı temizler) */
float   temp_raw_c(void);
float   temp_filt_c(void);
float   temp_vdda_mv(void);
uint8_t temp_sensor_fault(void);

#endif
