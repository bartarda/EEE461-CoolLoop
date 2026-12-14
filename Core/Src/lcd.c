#include "lcd.h"

/* PCF8574 backpack pin eşlemesi (0x27 kartlarda standart):
   P0=RS, P1=RW, P2=EN, P3=arka ışık, P4..P7=D4..D7 */
#define LCD_RS 0x01
#define LCD_EN 0x04
#define LCD_BL 0x08

static I2C_HandleTypeDef *lcd_i2c;
static uint16_t lcd_addr;                 /* HAL'in istediği 8 bitlik adres */

static void pcf_write(uint8_t data)
{
  HAL_I2C_Master_Transmit(lcd_i2c, lcd_addr, &data, 1, 10);
}

static void lcd_write4(uint8_t bits)      /* üst 4 bit veri + RS */
{
  pcf_write(bits | LCD_BL | LCD_EN);      /* EN = 1 */
  pcf_write(bits | LCD_BL);               /* EN = 0: LCD bu kenarda okur */
}

static void lcd_send(uint8_t value, uint8_t mode)   /* mode: 0 = komut, LCD_RS = karakter */
{
  lcd_write4((value & 0xF0) | mode);
  lcd_write4((uint8_t)(value << 4) | mode);
}

static void lcd_cmd(uint8_t c) { lcd_send(c, 0); }

void lcd_init(I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
  lcd_i2c  = hi2c;
  lcd_addr = (uint16_t)(addr7 << 1);

  pcf_write(LCD_BL);                      /* tüm hatlar 0, arka ışık açık */
  HAL_Delay(50);                          /* LCD'nin açılmasını bekle */
  lcd_write4(0x30); HAL_Delay(5);         /* HD44780 başlatma sırası */
  lcd_write4(0x30); HAL_Delay(1);
  lcd_write4(0x30); HAL_Delay(1);
  lcd_write4(0x20); HAL_Delay(1);         /* 4 bit moda geç */

  lcd_cmd(0x28);                          /* 4 bit, 2 satır, 5x8 */
  lcd_cmd(0x08);                          /* ekran kapalı */
  lcd_clear();
  lcd_cmd(0x06);                          /* yazdıkça imleç sağa */
  lcd_cmd(0x0C);                          /* ekran açık, imleç gizli */
}

void lcd_clear(void)
{
  lcd_cmd(0x01);
  HAL_Delay(2);                           /* silme komutu ~1.5 ms sürer */
}

void lcd_set_cursor(uint8_t col, uint8_t row)
{
  lcd_cmd(0x80 | ((row ? 0x40 : 0x00) + col));
}

void lcd_print(const char *s)
{
  while (*s) lcd_send((uint8_t)*s++, LCD_RS);
}
