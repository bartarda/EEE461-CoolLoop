#include "app.h"
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "lcd.h"
#include "temp.h"
#include <stdio.h>

/* ---------- Scheduler ---------- */
typedef struct {
  uint32_t period_ms;
  uint32_t next_ms;
  void (*fn)(void);
} task_t;

static void task_ui(void);
static void task_telemetry(void);
static void task_lcd(void);

static task_t tasks[] = {
  { 100, 0, task_ui },          /* encoder ve buton */
  { 100, 0, task_telemetry },   /* UART satırı */
  { 500, 0, task_lcd },         /* ekran */
};
#define N_TASKS (sizeof tasks / sizeof tasks[0])

/* ---------- Paylaşılan durum ---------- */
static int      enc_pos;        /* encoder konumu (çentik) */
static uint16_t sw_count;       /* butona basma sayısı */
static char     buf[96];        /* UART satırı */

static void uart_send(int len)
{
  if (len > 0) HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)len, 100);
}

/* ---------- Açılış ---------- */
void app_init(void)
{
  int n = snprintf(buf, sizeof buf, "SYSCLK = %lu Hz\r\n",
                   (unsigned long)HAL_RCC_GetSysClockFreq());
  uart_send(n);

  for (uint8_t addr = 1; addr < 128; addr++) {                /* I2C taraması */
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 2, 10) == HAL_OK) {
      n = snprintf(buf, sizeof buf, "I2C cihaz bulundu: 0x%02X\r\n", addr);
      uart_send(n);
    }
  }

  lcd_init(&hi2c1, 0x27);
  lcd_set_cursor(0, 0); lcd_print("CoolLoop");
  lcd_set_cursor(0, 1); lcd_print("EEE461");

  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);             /* encoder */
  temp_start();                                               /* ADC + DMA + TIM3 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);                   /* buzzer, sessiz (CCR2 = 0) */

  uint32_t now = HAL_GetTick();
  for (uint32_t i = 0; i < N_TASKS; i++) tasks[i].next_ms = now + tasks[i].period_ms;
}

/* ---------- Ana döngü ---------- */
static void task_control(void);

void app_loop(void)
{
  if (temp_tick_pending()) task_control();                    /* 100 ms, ADC'den */

  uint32_t now = HAL_GetTick();
  for (uint32_t i = 0; i < N_TASKS; i++) {
    if ((int32_t)(now - tasks[i].next_ms) >= 0) {
      tasks[i].next_ms += tasks[i].period_ms;
      tasks[i].fn();
    }
  }
}

/* ---------- Görevler ---------- */
static void task_control(void)                                /* 100 ms */
{
  HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);                 /* canlılık işareti */
}

static void task_ui(void)                                     /* 100 ms */
{
  enc_pos = (int16_t)__HAL_TIM_GET_COUNTER(&htim1) / 4;       /* her çentik 4 sayım */

  static uint8_t sw_prev = 1;                                 /* 100 ms örnekleme bounce'u eler */
  uint8_t sw_now = (uint8_t)HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin);
  if (sw_prev && !sw_now) sw_count++;
  sw_prev = sw_now;
}

static void task_telemetry(void)                              /* 100 ms */
{
  int tr = (int)(temp_raw_c() * 100.0f);
  int tf = (int)(temp_filt_c() * 100.0f);
  int n = snprintf(buf, sizeof buf,
                   "T=%d.%02d C  T_f=%d.%02d C  fault=%d  enc=%d  sw=%u\r\n",
                   tr / 100, tr % 100, tf / 100, tf % 100,
                   temp_sensor_fault(), enc_pos, sw_count);
  uart_send(n);
}

static void task_lcd(void)                                    /* 500 ms */
{
  char line[17];
  int t10 = (int)(temp_filt_c() * 10.0f + 0.5f);
  snprintf(line, sizeof line, "T:%3d.%dC        ", t10 / 10, t10 % 10);
  lcd_set_cursor(0, 0); lcd_print(line);
  snprintf(line, sizeof line, "%-16s", temp_sensor_fault() ? "SENSOR FAULT" : "Sensor OK");
  lcd_set_cursor(0, 1); lcd_print(line);
}
