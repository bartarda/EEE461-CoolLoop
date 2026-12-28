#ifndef LCD_H
#define LCD_H

#include "main.h"

/* Hepsi 1 = tamam, 0 = ekran cevap vermiyor döner */
uint8_t lcd_init(I2C_HandleTypeDef *hi2c, uint8_t addr7);
uint8_t lcd_show(uint8_t row, const char *text);   /* satırı yazar, yalnız değişen kısmı gönderir */
uint8_t lcd_resync(void);                          /* bozulan ekranı düzeltir, yazı silinmez */

#endif
