#include "app.h"
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "lcd.h"
#include "temp.h"
#include "fsm.h"
#include <stdio.h>
#include <stdarg.h>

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

static char buf[96];            /* UART satırı */

static void uart_send(int len)
{
  if (len > 0) HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)len, 100);
}

/* LCD satırını yaz: 16 karaktere boşlukla tamamlar ya da keser */
static void lcd_line(uint8_t row, const char *fmt, ...)
{
  char tmp[32], line[17];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(tmp, sizeof tmp, fmt, ap);
  va_end(ap);
  snprintf(line, sizeof line, "%-16.16s", tmp);
  lcd_set_cursor(0, row);
  lcd_print(line);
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
  lcd_line(0, "CoolLoop");
  lcd_line(1, "EEE461");

  fsm_init();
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
  fsm_step(temp_filt_c(), temp_sensor_fault(), 0);            /* fan arızası: 5. adımda */
}

static void task_ui(void)                                     /* 100 ms */
{
  static int prev_detent = 0;
  int detent = (int16_t)__HAL_TIM_GET_COUNTER(&htim1) / 4;    /* her çentik 4 sayım */
  if (detent != prev_detent) {
    fsm_encoder(detent - prev_detent);
    prev_detent = detent;
  }

  static uint8_t sw_prev = 1;                                 /* 100 ms örnekleme bounce'u eler */
  uint8_t sw_now = (uint8_t)HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin);
  if (sw_prev && !sw_now) fsm_button();                       /* 1 → 0: basıldı */
  sw_prev = sw_now;
}

static void task_telemetry(void)                              /* 100 ms */
{
  int t = (int)(temp_filt_c() * 100.0f);
  int n = snprintf(buf, sizeof buf,
                   "st=%-7s T=%d.%02d Ton=%d n*=%d flt=0x%02X\r\n",
                   fsm_state_name(), t / 100, t % 100,
                   fsm_t_on(), fsm_target_rpm(), fsm_faults());
  uart_send(n);
}

static void task_lcd(void)                                    /* 500 ms */
{
  int t10 = (int)(temp_filt_c() * 10.0f + 0.5f);
  lcd_line(0, "%-7s T:%3d.%dC", fsm_state_name(), t10 / 10, t10 % 10);

  switch (fsm_state()) {
    case ST_INIT:    lcd_line(1, "Starting...");                                   break;
    case ST_AUTO:    lcd_line(1, "Ton:%2d n*:%4d", fsm_t_on(), fsm_target_rpm());  break;
    case ST_STANDBY: lcd_line(1, "Ton:%2d FAN OFF", fsm_t_on());                   break;
    case ST_MANUAL:  lcd_line(1, "SET n*:%4d rpm", fsm_manual_rpm());              break;
    case ST_FAULT: {
      uint8_t f = fsm_faults();
      lcd_line(1, "ERR:%s%s%s",
               (f & FAULT_SENSOR)   ? " SENS" : "",
               (f & FAULT_OVERTEMP) ? " OVT"  : "",
               (f & FAULT_FAN)      ? " FAN"  : "");
      break;
    }
  }
}
