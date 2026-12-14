#ifndef LCD_H
#define LCD_H

#include "main.h"

void lcd_init(I2C_HandleTypeDef *hi2c, uint8_t addr7);
void lcd_clear(void);
void lcd_set_cursor(uint8_t col, uint8_t row);
void lcd_print(const char *s);

#endif
