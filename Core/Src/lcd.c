#include "lcd.h"
#include <string.h>

/* HD44780 uyumlu 16x2 LCD, arkasındaki PCF8574 I2C kartıyla, 4 bit.
   PCF8574 çıkışları: P0 RS, P1 RW, P2 EN, P3 arka ışık, P4-P7 D4-D7.

   LCD'ye giden her byte 4 I2C byte'ı eder: üst yarım EN=1, EN=0, alt yarım EN=1, EN=0.
   Değişen karakterler tek I2C mesajında gider: 100 kHz'te karakter başına 0.36 ms,
   iki satırın tamamı en çok 12.5 ms. */
#define LCD_RS      0x01u
#define LCD_EN      0x04u
#define LCD_BL      0x08u
#define COLS        16u
#define TIMEOUT_MS  20u

static I2C_HandleTypeDef *bus;
static uint16_t addr;
static char     shown[2][COLS];              /* ekranda şu an yazan; 0 = bilinmiyor */
static uint8_t  out[(1u + COLS) * 4u];       /* imleç komutu + en çok 16 karakter */
static uint16_t n_out;

static void put(uint8_t value, uint8_t rs)
{
  uint8_t hi = (uint8_t)((value & 0xF0u) | rs | LCD_BL);
  uint8_t lo = (uint8_t)(((value << 4) & 0xF0u) | rs | LCD_BL);
  out[n_out++] = hi | LCD_EN;
  out[n_out++] = hi;
  out[n_out++] = lo | LCD_EN;
  out[n_out++] = lo;
}

static uint8_t send(void)
{
  uint8_t ok = HAL_I2C_Master_Transmit(bus, addr, out, n_out, TIMEOUT_MS) == HAL_OK;
  n_out = 0;
  return ok;
}

static void half(uint8_t hi)                           /* tek yarım byte: arayüz ayarı */
{
  out[n_out++] = hi | LCD_BL | LCD_EN;
  out[n_out++] = hi | LCD_BL;
}

/* Yarım byte sırası kaymış olsa da ekranı 4 bit moda getirir. Bayt aralığı 90 µs olduğu
   için LCD'nin 40-100 µs'lik beklemeleri kendiliğinden sağlanır. */
static uint8_t enter_4bit(uint32_t first_wait_ms)
{
  memset(shown, 0, sizeof shown);                      /* sonraki lcd_show iki satırı da baştan yazar */
  half(0x30);
  if (!send()) return 0;
  HAL_Delay(first_wait_ms);
  half(0x30); half(0x30);                              /* üç kez "8 bit", sonra "4 bit" */
  half(0x20);
  put(0x28, 0);                                        /* 4 bit, 2 satır, 5x8 */
  put(0x0C, 0);                                        /* ekran açık, imleç kapalı */
  put(0x06, 0);                                        /* yazdıkça sağa ilerle */
  return send();
}

uint8_t lcd_resync(void) { return enter_4bit(2); }

uint8_t lcd_init(I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
  bus = hi2c;
  addr = (uint16_t)(addr7 << 1);
  n_out = 0;
  out[n_out++] = LCD_BL;                               /* EN = 0 */
  if (!send()) return 0;
  HAL_Delay(50);                                       /* LCD'nin açılmasını bekle */
  if (!enter_4bit(5)) return 0;
  put(0x01, 0);                                        /* ekranı sil */
  uint8_t ok = send();
  HAL_Delay(2);
  return ok;
}

uint8_t lcd_show(uint8_t row, const char *text)
{
  char want[COLS];
  uint8_t i = 0;
  while (i < COLS && text[i]) { want[i] = text[i]; i++; }
  while (i < COLS) want[i++] = ' ';

  char *now = shown[row ? 1 : 0];
  uint8_t a = 0, b = COLS;                             /* değişen aralık: a .. b-1 */
  while (a < COLS && want[a] == now[a]) a++;
  if (a == COLS) return 1;                             /* değişen yok */
  while (want[b - 1] == now[b - 1]) b--;

  put((uint8_t)(0x80u | (row ? 0x40u : 0u) | a), 0);   /* imleci ilk değişen karaktere götür */
  for (i = a; i < b; i++) put((uint8_t)want[i], LCD_RS);
  if (!send()) {
    memset(now, 0, COLS);                              /* ne kadarı yazıldı belli değil */
    return 0;
  }
  memcpy(now, want, COLS);
  return 1;
}
