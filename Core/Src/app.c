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
#include "control.h"
#include "proto.h"
#include <stdio.h>
#include <stdarg.h>

/* 0: PC aracına CRC'li paket gönder (coolloop.py). 1: PuTTY için okunur satır */
#define TELEMETRY_TEXT 0

#define LCD_ADDR       0x27
#define ENC_DIR        1              /* encoder ters sayarsa -1 yapın */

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

  proto_init();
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
static void handle_commands(void);

void app_loop(void)
{
  if (temp_tick_pending()) task_control();                    /* 100 ms, ADC'den */

  handle_commands();                                          /* PC'den gelen komutlar */
  proto_poll();                                               /* sıradaki paketi gönder */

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
  fsm_step(temp_filt_c(), temp_sensor_fault(), control_fan_fault());
  alarm_set(fsm_faults());
  if (fsm_state() != ST_MANUAL) control_open_loop(-1);         /* açık çevrim yalnız MANUAL'da */
  control_step(fsm_target_rpm(), fsm_state() == ST_FAULT);    /* PI; FAULT'ta %100 */
}

/* Basamak testi: MANUAL'da mavi buton (B1) hedefi 600 <-> 1500 rpm yapar */
static void step_test_button(void)
{
  static uint8_t prev = 1;
  uint8_t now = (uint8_t)HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);
  if (prev && !now && fsm_state() == ST_MANUAL) {
    int goal = (fsm_manual_rpm() < 1500) ? 1500 : 600;
    fsm_encoder((goal - fsm_manual_rpm()) / 50);              /* bir çentik 50 rpm */
  }
  prev = now;
}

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

  step_test_button();
}

static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static uint8_t run_command(const proto_msg_t *m)
{
  uint16_t v = (m->len >= 2) ? get_u16(m->data) : 0;

  switch (m->type) {
    case CMD_SET_MODE:
      if (m->len != 1)     return ACK_BAD_LENGTH;
      if (m->data[0] > 1)  return ACK_BAD_VALUE;
      return fsm_set_manual(m->data[0]) ? ACK_OK : ACK_BAD_STATE;

    case CMD_SET_RPM:
      if (m->len != 2)              return ACK_BAD_LENGTH;
      if (fsm_state() != ST_MANUAL) return ACK_BAD_STATE;
      if (!fsm_set_rpm(v))          return ACK_BAD_VALUE;
      control_open_loop(-1);
      return ACK_OK;

    case CMD_SET_TON:                                         /* şimdilik tam derece */
      if (m->len != 2) return ACK_BAD_LENGTH;
      return (v % 10 == 0 && fsm_set_t_on(v / 10)) ? ACK_OK : ACK_BAD_VALUE;

    case CMD_SET_GAINS: {
      if (m->len != 4) return ACK_BAD_LENGTH;
      uint16_t ki = get_u16(&m->data[2]);
      if (v > 1000 || ki > 1000) return ACK_BAD_VALUE;
      control_set_gains(v / 1000.0f, ki / 1000.0f);
      return ACK_OK;
    }

    case CMD_OPEN_LOOP:
      if (m->len != 2)              return ACK_BAD_LENGTH;
      if (fsm_state() != ST_MANUAL) return ACK_BAD_STATE;
      if (v == 0xFFFF) { control_open_loop(-1); return ACK_OK; }
      if (v > 1000)                 return ACK_BAD_VALUE;
      control_open_loop(v);
      return ACK_OK;

    case CMD_TEST_HANG: return ACK_BAD_STATE;                 /* watchdog eklenince açılacak */
    default:            return ACK_UNKNOWN;
  }
}

static void handle_commands(void)
{
  proto_msg_t m;
  while (proto_receive(&m)) {
    uint8_t ack[3] = { m.type, m.seq, run_command(&m) };
    proto_send(MSG_ACK, ack, sizeof ack);
  }
}

static void task_telemetry(void)                              /* 100 ms */
{
#if TELEMETRY_TEXT
  int t = (int)(temp_filt_c() * 100.0f);
  int n = snprintf(buf, sizeof buf,
                   "d=%u rpm=%lu st=%-7s T=%d.%02d Ton=%d n*=%d flt=0x%02X alm=%d key=%d enc=%d\r\n",
                   fan_duty(), (unsigned long)fan_rpm(),
                   fsm_state_name(), t / 100, t % 100,
                   fsm_t_on(), fsm_target_rpm(), fsm_faults(), alarm_is_active(),
                   (int)HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin),
                   (int)(int16_t)__HAL_TIM_GET_COUNTER(&htim1));   /* ham encoder sayacı */
  uart_send(n);
#else
  int16_t  t   = (int16_t)(temp_filt_c() * 100.0f);
  uint16_t ref = (uint16_t)fsm_target_rpm();
  uint16_t n   = (uint16_t)fan_rpm();
  uint16_t d   = fan_permille();
  uint16_t v   = (uint16_t)temp_vdda_mv();
  uint8_t  flags = (uint8_t)((alarm_is_active() ? 1 : 0) |
                   (HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin) ? 2 : 0));
  uint8_t p[14] = {
    (uint8_t)fsm_state(), fsm_faults(),
    (uint8_t)t,   (uint8_t)((uint16_t)t >> 8),                /* 0.01 C */
    (uint8_t)(fsm_t_on() * 2), flags,                         /* 0.5 C */
    (uint8_t)ref, (uint8_t)(ref >> 8),                        /* rpm */
    (uint8_t)n,   (uint8_t)(n >> 8),                          /* rpm */
    (uint8_t)d,   (uint8_t)(d >> 8),                          /* binde */
    (uint8_t)v,   (uint8_t)(v >> 8)                           /* VDDA, mV */
  };
  proto_send(MSG_TELEMETRY, p, sizeof p);
#endif
}

static void task_lcd(void)                                    /* 500 ms */
{
  if (!lcd_check()) return;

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
}
