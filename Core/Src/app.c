#include "app.h"
#include "main.h"
#include "alarm.h"
#include "comm.h"
#include "control.h"
#include "curve.h"
#include "diag.h"
#include "fan.h"
#include "fsm.h"
#include "i2c.h"
#include "lcd.h"
#include "learn.h"
#include "micros.h"
#include "power.h"
#include "supervisor.h"
#include "temp.h"
#include "tim.h"
#include <stdarg.h>
#include <stdio.h>

#define LCD_ADDR        0x27
#define LCD_RETRY       5              /* ekran yokken 5 x 200 ms = 1 s'de bir dene */
#define LCD_RESYNC      50             /* 10 s'de bir ekranı eşitle */
#define ENC_DIR         1              /* encoder ters sayarsa -1 yapın */
#define LEARN_HOLD      100            /* mavi buton 100 x 20 ms = 2 s basılı: fanı öğren */
#define BACKUP_EXIT     30             /* LM35 3 s sağlam okununca yedekten ona dön */
#define NOTE_FRAMES     20             /* geçici yazılar 20 x 200 ms = 4 s durur */

/* ---------- Scheduler ----------
   Kontrol tick'i ADC'den gelir (100 ms), diğer görevler SysTick'e göre çalışır. */
typedef struct {
  uint32_t period_ms;
  uint32_t next_ms;
  void   (*fn)(void);
  uint8_t  alive;                      /* watchdog için bit; 0 = izlenmez */
} task_t;

static void task_ui(void);
static void task_lcd(void);

static task_t tasks[] = {
  {   20, 0, task_ui,    SUP_UI },     /* encoder ve butonlar */
  {   50, 0, alarm_task, SUP_ALARM },  /* buzzer desenleri */
  {  200, 0, task_lcd,   SUP_LCD },    /* ekran, 5 Hz */
  {  200, 0, power_task, 0 },          /* 12 V gerilimi ve fan akımı */
  {  500, 0, comm_health, 0 },         /* akım, teşhis, öğrenme */
  { 1000, 0, comm_diag,  0 },          /* tanı paketi */
};
#define N_TASKS (sizeof tasks / sizeof tasks[0])

/* ---------- Ekran ---------- */
static uint8_t  lcd_ok;                /* 1 = LCD takılı ve başlatıldı */
static uint8_t  lcd_frames;
static uint32_t ui_latency;
static char     note[17];              /* alt satırda geçici yazı */
static uint8_t  note_left;
static uint8_t  backup;                /* 1 = LM35 yerine işlemcinin iç sensörü */

static void lcd_note(const char *fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(note, sizeof note, fmt, ap);
  va_end(ap);
  note_left = NOTE_FRAMES;
}

static uint8_t lcd_connect(void)
{
  if (HAL_I2C_IsDeviceReady(&hi2c1, LCD_ADDR << 1, 2, 5) == HAL_OK && lcd_init(&hi2c1, LCD_ADDR)) return 1;
  HAL_I2C_DeInit(&hi2c1);                                     /* takılı kalan BUSY bayrağını temizle */
  MX_I2C1_Init();
  return 0;
}

/* Bir satır en çok 16 karakter; fazlasını lcd_show keser, eksiğini boşlukla doldurur */
static void lcd_text(char *a, char *b, size_t size)
{
  int t10 = (int)((backup ? temp_backup_c() : temp_filt_c()) * 10.0f + 0.5f), ton10 = fsm_t_on_x2() * 5;
  char src = backup ? '*' : ' ';                              /* * = sıcaklık yedek sensörden */
  uint8_t flip = (HAL_GetTick() / 1000u) & 1u;                /* 1 s'de bir değişen yazılar */
  unsigned long rpm = fan_rpm();
  char t[16], ton[16];
  snprintf(t, sizeof t, "%d.%d", t10 / 10, (t10 < 0 ? -t10 : t10) % 10);
  snprintf(ton, sizeof ton, "%d.%d", ton10 / 10, ton10 % 10);

  switch (fsm_state()) {
    case ST_INIT:
      snprintf(a, size, "CoolLoop  EEE461");
      snprintf(b, size, "Fan test %4lurpm", rpm);
      break;
    case ST_AUTO:                                             /* ölçülen / ayarlanan */
      snprintf(a, size, "AUTO %c%4s/%sC", src, t, ton);
      snprintf(b, size, "%4lu/%4drpm%3u%%", rpm, fsm_target_rpm(), fan_duty());
      break;
    case ST_STANDBY:
      snprintf(a, size, "STBY %c%4s/%sC", src, t, ton);
      snprintf(b, size, "FAN OFF  %4lurpm", rpm);
      break;
    case ST_MANUAL:
      snprintf(a, size, "MANUAL   %c%5sC", src, t);
      if (control_is_open_loop()) snprintf(b, size, "%4lurpm duty%3u%%", rpm, fan_duty());
      else snprintf(b, size, "%4lu/%4drpm%3u%%", rpm, fsm_manual_rpm(), fan_duty());
      break;
    case ST_LEARN:
      snprintf(a, size, "LEARN FAN  %3u%%", learn_progress());
      snprintf(b, size, "duty%3u%% %4lurpm", fan_duty(), rpm);
      break;
    case ST_FAULT: {
      uint8_t f = fsm_faults();
      const char *how = alarm_is_active() ? "ERR" : "MUT";
      snprintf(a, size, "FAULT%10sC", t);
      if (f == FAULT_FAN) { snprintf(b, size, "%s: %s", how, diag_name()); break; }      /* nedeniyle */
      if (f == FAULT_SENSOR && flip) { snprintf(b, size, "PUSH = BACKUP"); break; }
      snprintf(b, size, "%s:%s%s%s", how,
               (f & FAULT_SENSOR)   ? " SENS" : "",
               (f & FAULT_OVERTEMP) ? " OVT"  : "",
               (f & FAULT_FAN)      ? " FAN"  : "");
      break;
    }
  }

  if (note_left) snprintf(b, size, "%s", note);
  else if (diag_warning() && flip) snprintf(b, size, "! %s", diag_code() == DIAG_AIRFLOW ? "AIR BLOCKED" : diag_name());
}

static void lcd_update(void)
{
  if (!lcd_ok) return;
  char a[40], b[40];
  lcd_text(a, b, sizeof a);
  lcd_ok = lcd_show(0, a) && lcd_show(1, b);                  /* hata olursa task_lcd yeniden bağlanır */
}

static void task_lcd(void)                                    /* 200 ms */
{
  static uint8_t wait, age;
  if (!lcd_ok) {
    if (wait) { wait--; return; }
    wait = LCD_RETRY - 1;
    lcd_ok = lcd_connect();
    age = 0;
  }
  lcd_update();
  if (!lcd_ok) return;
  lcd_frames++;
  if (note_left) note_left--;
  if (++age >= LCD_RESYNC) {                                  /* parazitle bozulduysa düzelt; yazı sonraki yenilemede gider */
    age = 0;
    lcd_ok = lcd_resync();
  }
}

uint8_t  app_lcd_ok(void)        { return lcd_ok; }
uint8_t  app_lcd_frames(void)    { uint8_t n = lcd_frames; lcd_frames = 0; return n; }
uint32_t app_ui_latency_us(void) { uint32_t us = ui_latency; ui_latency = 0; return us; }

/* ---------- Öğrenme ve yedek sensör ---------- */
uint8_t app_backup(void) { return backup; }

uint8_t app_learn(uint8_t on)
{
  if (!on) { learn_stop(); return 1; }
  if (!fsm_learn(1)) return 0;
  control_reset();
  learn_start();
  return 1;
}

static void learn_finished(void)
{
  fsm_learn(0);
  switch (learn_result()) {
    case LEARN_OK:     lcd_note("LEARNED %d-%d", curve_rpm_min(), curve_rpm_max()); break;
    case LEARN_NO_FAN: lcd_note("LEARN: NO SPIN"); break;
    case LEARN_NO_PWM: lcd_note("LEARN: NO PWM");  break;
    default:           lcd_note("LEARN STOPPED");  break;
  }
  comm_curve();                                               /* ölçülen eğriyi PC'ye gönder */
}

/* ---------- Encoder ve butonlar ---------- */
typedef struct {
  uint8_t  stable, last;               /* 1 = bırakılmış */
  uint32_t since;                      /* basış en erken bu anda oldu, µs */
} button_t;

/* İki ardışık okuma (20 ms) aynıysa kabul et. Basıldığı anda 1 döner. */
static uint8_t button_pressed(button_t *b, uint8_t raw, uint32_t t_prev)
{
  uint8_t press = 0;
  if (raw != b->last) {
    if (raw != b->stable) b->since = t_prev;
  } else if (raw != b->stable) {
    b->stable = raw;
    press = (raw == 0);
  }
  b->last = raw;
  return press;
}

/* Bir çentik 4 sayım. 3 sayımda kabul eder; duruş bir sayım kaysa da çentik atlamaz. */
static int encoder_steps(void)
{
  static uint16_t base;
  int16_t d = (int16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim1) - base);
  int n = (d >= 3) ? (d + 1) / 4 : (d <= -3) ? (d - 1) / 4 : 0;
  base = (uint16_t)(base + 4 * n);
  return ENC_DIR * n;
}

static void task_ui(void)                                     /* 20 ms */
{
  static button_t key = { 1, 1, 0 }, blue = { 1, 1, 0 };
  static uint32_t t_prev;              /* bir önceki okuma: girdi en erken bundan sonra değişti */
  uint32_t t_now = micros();
  if (t_prev == 0) t_prev = t_now;
  uint32_t since = t_prev;
  uint8_t  changed = 0;

  int steps = encoder_steps();
  if (steps) {
    control_open_loop(-1);                                    /* topuz, PC'nin sabit duty'sini iptal eder */
    fsm_encoder(steps);
    changed = 1;
  }

  if (button_pressed(&key, (uint8_t)HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin), t_prev)) {
    alarm_click();
    if (fsm_state() == ST_FAULT) {                            /* FAULT'ta: alarmı sustur */
      alarm_mute();
      if (fsm_faults() == FAULT_SENSOR) backup = 1;           /* LM35 kopuk: yedek sensörle devam et */
    }
    else if (fsm_state() == ST_LEARN) learn_stop();
    else if (alarm_is_active())       alarm_mute();           /* hava yolu uyarısını sustur */
    else                              fsm_button();           /* diğerlerinde: mod değiştir */
    since = key.since;
    changed = 1;
  }

  /* Basamak testi: MANUAL'da mavi buton (B1) hedefi 600 <-> 1500 rpm yapar */
  if (button_pressed(&blue, (uint8_t)HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin), t_prev) && fsm_state() == ST_MANUAL) {
    int goal = (fsm_manual_rpm() < 1500) ? 1500 : 600;
    control_open_loop(-1);
    fsm_set_rpm(goal);
    since = blue.since;
    changed = 1;
  }

  static uint8_t held;                                        /* mavi buton 2 s basılı: öğrenmeyi başlat / durdur */
  if (blue.stable) held = 0;
  else if (held < LEARN_HOLD && ++held == LEARN_HOLD) {
    alarm_click();
    app_learn(fsm_state() != ST_LEARN);
  }

  if (changed && lcd_ok) {                                    /* ekranı hemen yenile (NFR-2) */
    note_left = 0;
    lcd_update();
    uint32_t us = micros() - since;                           /* girdinin olabileceği en erken andan beri */
    if (us > ui_latency) ui_latency = us;
  }
  t_prev = t_now;
}

/* ---------- Kontrol ---------- */
static void task_control(void)                                /* 100 ms */
{
  HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);                 /* canlılık işareti */
  static uint8_t n_good;
  uint8_t lm35_bad = temp_sensor_fault();
  if (lm35_bad || !backup) n_good = 0;
  else if (++n_good >= BACKUP_EXIT) backup = 0;

  fsm_step(backup ? temp_backup_c() : temp_filt_c(), lm35_bad && !backup, control_fan_fault());
  diag_step();
  alarm_set((uint8_t)(fsm_faults() | (diag_warning() ? FAULT_WARNING : 0)));

  if (learn_active() && fsm_state() != ST_LEARN) learn_stop();   /* arıza çıktı: öğrenmeyi bırak */
  if (fsm_state() == ST_LEARN) {
    learn_step();
    if (learn_active()) return;
    learn_finished();
  }
  if (fsm_state() != ST_MANUAL) control_open_loop(-1);        /* açık çevrim yalnız MANUAL'da */
  control_step(fsm_target_rpm(), fsm_full_speed());
}

/* ---------- Açılış ve ana döngü ---------- */
void app_init(void)
{
  fan_init();                                                 /* PWM %100, tach ölçümü, µs sayacı */
  curve_init();                                               /* öğrenilen fan eğrisi; gerekirse Flash silinir (1-2 s) */
  fsm_init();
  alarm_init();
  sup_init();                                                 /* reset sebebi, watchdog */

  comm_print("\r\nSYSCLK = %lu Hz, reset: %s\r\n", (unsigned long)HAL_RCC_GetSysClockFreq(), sup_reset_name());
  lcd_ok = lcd_connect();
  if (lcd_ok) comm_print("I2C cihaz bulundu: 0x%02X\r\n", LCD_ADDR);
  else        comm_print("LCD takili degil, ekransiz devam\r\n");
  lcd_update();
  comm_init();

  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);             /* encoder */
  temp_start();                                               /* ADC + DMA + TIM3 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);                   /* buzzer kanalı */
  alarm_click();                                              /* açılış tıkı */

  uint32_t now = HAL_GetTick();
  for (uint32_t i = 0; i < N_TASKS; i++) tasks[i].next_ms = now + tasks[i].period_ms;
}

void app_loop(void)
{
  if (temp_tick_pending()) {                                  /* 100 ms, ADC'den */
    task_control();
    comm_telemetry();
    sup_checkin(SUP_CONTROL);
  }

  comm_poll();                                                /* PC komutları ve gönderme */

  uint32_t now = HAL_GetTick();
  for (uint32_t i = 0; i < N_TASKS; i++) {
    if ((int32_t)(now - tasks[i].next_ms) >= 0) {
      tasks[i].next_ms += tasks[i].period_ms;
      tasks[i].fn();
      sup_checkin(tasks[i].alive);
    }
  }

  sup_end_of_loop();                                          /* watchdog'u yenile, sonra uyu */
}
