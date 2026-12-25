#include "app.h"
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "lcd.h"
#include "temp.h"
#include "fsm.h"
#include "alarm.h"
#include "fan.h"
#include <stdio.h>
#include <stdarg.h>

/* 1: fan testi. Kart üstündeki mavi buton (B1) duty'yi adım adım değiştirir.
   0: normal çalışma. Fan hızı FSM'in hedefinden gelir. */
#define FAN_TEST_MODE  0

#define LCD_ADDR       0x27
#define ENC_DIR        1              /* encoder ters sayarsa -1 yapın */
#define FAN_DUTY_MIN   15             /* duran fan %10 ile kalkmıyor (ölçüm, 25.12) */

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
  {  50, 0, alarm_task },       /* buzzer desenleri */
  {  50, 0, task_ui },          /* encoder ve butonlar */
  { 100, 0, task_telemetry },   /* UART satırı */
  { 500, 0, task_lcd },         /* ekran */
};
#define N_TASKS (sizeof tasks / sizeof tasks[0])

static char    buf[128];        /* UART satırı */
static uint8_t lcd_ok;          /* 1 = LCD takılı ve başlatıldı */

static void uart_send(int len)
{
  if (len <= 0) return;
  if (len >= (int)sizeof buf) len = (int)sizeof buf - 1;       /* satır kesildiyse */
  HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)len, 100);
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

/* LCD takılı mı? Değilse ekran atlanır, program beklemez. Sonradan takılırsa başlatılır. */
static uint8_t lcd_check(void)
{
  if (HAL_I2C_IsDeviceReady(&hi2c1, LCD_ADDR << 1, 2, 5) != HAL_OK) {
    lcd_ok = 0;
    HAL_I2C_DeInit(&hi2c1);                                   /* takılı kalan BUSY bayrağını temizle */
    MX_I2C1_Init();
    return 0;
  }
  if (!lcd_ok) {
    lcd_init(&hi2c1, LCD_ADDR);
    lcd_ok = 1;
  }
  return 1;
}

/* ---------- Açılış ---------- */
void app_init(void)
{
  int n = snprintf(buf, sizeof buf, "SYSCLK = %lu Hz\r\n",
                   (unsigned long)HAL_RCC_GetSysClockFreq());
  uart_send(n);

  if (lcd_check()) {
    n = snprintf(buf, sizeof buf, "I2C cihaz bulundu: 0x%02X\r\n", LCD_ADDR);
    lcd_line(0, "CoolLoop");
    lcd_line(1, "EEE461");
  } else {
    n = snprintf(buf, sizeof buf, "LCD takili degil, ekransiz devam\r\n");
  }
  uart_send(n);

  fsm_init();
  fan_init();                                                 /* PWM %0, tach ölçümü */
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);             /* encoder */
  temp_start();                                               /* ADC + DMA + TIM3 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);                   /* buzzer kanalı */
  alarm_init();
  alarm_click();                                              /* açılış tıkı */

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
#if !FAN_TEST_MODE
/* Hedef hızı duty'ye çevirir: 25.12'de ölçülen tablo, araları doğrusal.
   Açık çevrim; 10. adımda üstüne PI kontrol gelecek. */
static uint8_t rpm_to_duty(int rpm)
{
  static const struct { int rpm, duty; } map[] = {
    { 335, 15 }, { 485, 20 }, { 770, 30 }, { 975, 40 }, { 1390, 60 }, { 1740, 80 }, { 2030, 100 }
  };
  const int last = (int)(sizeof map / sizeof map[0]) - 1;

  if (rpm <= 0)              return 0;                        /* fan kapalı */
  if (rpm <= map[0].rpm)     return FAN_DUTY_MIN;
  if (rpm >= map[last].rpm)  return 100;

  int i = 1;
  while (rpm > map[i].rpm) i++;
  int span = map[i].rpm - map[i - 1].rpm;
  return (uint8_t)(map[i - 1].duty +
                   ((rpm - map[i - 1].rpm) * (map[i].duty - map[i - 1].duty) + span / 2) / span);
}
#endif

static void task_control(void)                                /* 100 ms */
{
  HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);                 /* canlılık işareti */
  fsm_step(temp_filt_c(), temp_sensor_fault(), 0);            /* fan arızası: stall adımında */
  alarm_set(fsm_faults());
#if !FAN_TEST_MODE
  fan_set_duty(rpm_to_duty(fsm_target_rpm()));
#endif
}

#if FAN_TEST_MODE
/* B1'e her basışta sıradaki duty: önce yukarı (kalkma), sonra aşağı (durma) */
static void fan_test_button(void)
{
  static const uint8_t steps[] = { 0, 5, 10, 15, 20, 30, 40, 60, 80, 100,
                                   80, 60, 40, 30, 20, 15, 10, 5 };
  static uint8_t idx  = 0;
  static uint8_t prev = 1;
  uint8_t now = (uint8_t)HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);
  if (prev && !now) {                                         /* 1 -> 0: basıldı */
    idx = (uint8_t)((idx + 1u) % (sizeof steps));
    fan_set_duty(steps[idx]);
  }
  prev = now;
}
#endif

static void task_ui(void)                                     /* 50 ms */
{
  static int prev_detent = 0;
  int detent = (int16_t)__HAL_TIM_GET_COUNTER(&htim1) / 4;    /* her çentik 4 sayım */
  if (detent != prev_detent) {
    fsm_encoder(ENC_DIR * (detent - prev_detent));
    prev_detent = detent;
  }

  static uint8_t sw_prev = 1;
  uint8_t sw_now = (uint8_t)HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin);
  if (sw_prev && !sw_now) {                                   /* 1 -> 0: basıldı */
    alarm_click();
    if (fsm_state() == ST_FAULT) alarm_mute();                /* FAULT'ta: alarmı sustur */
    else                         fsm_button();                /* diğerlerinde: mod değiştir */
  }
  sw_prev = sw_now;

#if FAN_TEST_MODE
  fan_test_button();
#endif
}

static void task_telemetry(void)                              /* 100 ms */
{
  int t = (int)(temp_filt_c() * 100.0f);
  int n = snprintf(buf, sizeof buf,
                   "d=%u rpm=%lu st=%-7s T=%d.%02d Ton=%d n*=%d flt=0x%02X alm=%d key=%d enc=%d\r\n",
                   fan_duty(), (unsigned long)fan_rpm(),
                   fsm_state_name(), t / 100, t % 100,
                   fsm_t_on(), fsm_target_rpm(), fsm_faults(), alarm_is_active(),
                   (int)HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin),
                   (int)(int16_t)__HAL_TIM_GET_COUNTER(&htim1));   /* ham encoder sayacı */
  uart_send(n);
}

static void task_lcd(void)                                    /* 500 ms */
{
  if (!lcd_check()) return;

#if FAN_TEST_MODE
  lcd_line(0, "FAN TEST D:%3u%%", fan_duty());
  lcd_line(1, "%4lu rpm", (unsigned long)fan_rpm());
#else
  int t10 = (int)(temp_filt_c() * 10.0f + 0.5f);
  lcd_line(0, "%-7s T:%3d.%dC", fsm_state_name(), t10 / 10, t10 % 10);

  switch (fsm_state()) {
    case ST_INIT:    lcd_line(1, "Starting...");                                   break;
    case ST_AUTO:    lcd_line(1, "%4lu/%4d Ton:%2d", (unsigned long)fan_rpm(),
                              fsm_target_rpm(), fsm_t_on());                       break;
    case ST_STANDBY: lcd_line(1, "Ton:%2d FAN OFF", fsm_t_on());                   break;
    case ST_MANUAL:  lcd_line(1, "%4lu/%4d rpm", (unsigned long)fan_rpm(),
                              fsm_manual_rpm());                                   break;
    case ST_FAULT: {
      uint8_t f = fsm_faults();
      lcd_line(1, "%s:%s%s%s", alarm_is_active() ? "ERR" : "MUT",
               (f & FAULT_SENSOR)   ? " SENS" : "",
               (f & FAULT_OVERTEMP) ? " OVT"  : "",
               (f & FAULT_FAN)      ? " FAN"  : "");
      break;
    }
  }
#endif
}
