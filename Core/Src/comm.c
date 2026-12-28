#include "comm.h"
#include "app.h"
#include "alarm.h"
#include "control.h"
#include "curve.h"
#include "diag.h"
#include "fan.h"
#include "fsm.h"
#include "learn.h"
#include "power.h"
#include "probe.h"
#include "proto.h"
#include "supervisor.h"
#include "temp.h"
#include "usart.h"
#include <stdarg.h>
#include <stdio.h>

/* 0: PC aracına CRC'li paket gönder (coolloop.py). 1: PuTTY için okunur satır */
#define TELEMETRY_TEXT  0

#define TICK_US         100000         /* kontrol periyodunun olması gereken değeri */
#define HANG_DELAY_MS   50u            /* kilitlenmeden önce ACK gitsin */

static uint8_t  tx[PROTO_MAX_PAYLOAD], n_tx;
static uint8_t  hang;
static uint32_t hang_t;

/* ---------- Paket kurma ---------- */
static void add8(uint32_t v)  { tx[n_tx++] = (uint8_t)v; }
static void add16(uint32_t v) { add8(v); add8(v >> 8); }
static void add32(uint32_t v) { add16(v); add16(v >> 16); }

static uint32_t limit16(float v) { return v < 0.0f ? 0u : (v > 65535.0f ? 65535u : (uint32_t)(v + 0.5f)); }

static uint32_t signed16(float v) { return (uint32_t)(int32_t)(v > 32767.0f ? 32767.0f : (v < -32768.0f ? -32768.0f : v)); }

static uint32_t deviation(uint32_t period)              /* periyodun 100 ms'den farkı, µs, i16 */
{
  return period ? signed16((float)((int32_t)period - TICK_US)) : 0u;
}

static void send(uint8_t type)
{
  proto_send(type, tx, n_tx);
  n_tx = 0;
}

/* ---------- PC komutları ---------- */
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static uint8_t run_command(const proto_msg_t *m)
{
  uint16_t v = (m->len >= 2) ? get16(m->data) : 0;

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

    case CMD_SET_TON:                                   /* 0.5 °C adım */
      if (m->len != 2) return ACK_BAD_LENGTH;
      return (v % 5 == 0 && fsm_set_t_on_x2(v / 5)) ? ACK_OK : ACK_BAD_VALUE;

    case CMD_SET_GAINS: {
      if (m->len != 4) return ACK_BAD_LENGTH;
      uint16_t ki = get16(&m->data[2]);
      if (v > 1000 || ki > 1000) return ACK_BAD_VALUE;
      control_set_gains(v / 1000.0f, ki / 1000.0f);
      return ACK_OK;
    }

    case CMD_TEST_HANG:                                 /* ACK gittikten sonra comm_poll kilitler */
      if (m->len != 0) return ACK_BAD_LENGTH;
      hang = 1;
      hang_t = HAL_GetTick();
      return ACK_OK;

    case CMD_OPEN_LOOP:
      if (m->len != 2)              return ACK_BAD_LENGTH;
      if (fsm_state() != ST_MANUAL) return ACK_BAD_STATE;
      if (v == 0xFFFF) { control_open_loop(-1); return ACK_OK; }
      if (v > 1000)                 return ACK_BAD_VALUE;
      control_open_loop(v);
      return ACK_OK;

    case CMD_PROBE:
      if (m->len != 3) return ACK_BAD_LENGTH;
      return probe_start(m->data[0], get16(&m->data[1])) ? ACK_OK : ACK_BAD_VALUE;

    case CMD_LEARN:
      if (m->len != 1)    return ACK_BAD_LENGTH;
      if (m->data[0] > 3) return ACK_BAD_VALUE;
      if (m->data[0] == 2) { comm_curve(); return ACK_OK; }
      if (m->data[0] == 3) {
        curve_t c;
        if (fsm_state() == ST_LEARN) return ACK_BAD_STATE;
        curve_default(&c);
        curve_save(&c);
        comm_curve();
        return ACK_OK;
      }
      return app_learn(m->data[0]) ? ACK_OK : ACK_BAD_STATE;

    case CMD_AIRFLOW: {
      if (m->len != 4) return ACK_BAD_LENGTH;
      uint16_t ma = get16(&m->data[2]);
      if (v < 5 || v > 500 || ma < 20 || ma > 1000) return ACK_BAD_VALUE;
      if (fsm_state() == ST_LEARN) return ACK_BAD_STATE;
      curve_t c = *curve();
      c.tol_duty_pm = v;
      c.tol_ma_pm = ma;
      curve_save(&c);
      return ACK_OK;
    }

    default: return ACK_UNKNOWN;
  }
}

/* ---------- Dışarıya açık işlevler ---------- */
void comm_init(void) { proto_init(); }

void comm_print(const char *fmt, ...)
{
  static char line[128];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(line, sizeof line, fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n >= (int)sizeof line) n = (int)sizeof line - 1;       /* satır kesildiyse */
  HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)n, 100);
}

void comm_poll(void)
{
  proto_msg_t m;
  while (proto_receive(&m)) {
    uint8_t ack[3] = { m.type, m.seq, run_command(&m) };
    proto_send(MSG_ACK, ack, sizeof ack);
  }

  probe_result_t r;
  if (probe_done(&r)) {
    add32(r.n); add32(r.sum); add32(r.min); add32(r.max); add32(r.sum_high);
    send(MSG_PROBE);
  }

  proto_poll();

  if (hang && HAL_GetTick() - hang_t > HANG_DELAY_MS) {
    for (;;) { __NOP(); }                                    /* watchdog ~1 s sonra resetler */
  }
}

void comm_telemetry(void)
{
  if (TELEMETRY_TEXT) {
    int t = (int)(temp_filt_c() * 100.0f), ton = fsm_t_on_x2() * 5;
    comm_print("d=%u rpm=%lu st=%-7s T=%d.%02d Ton=%d.%d n*=%d flt=0x%02X alm=%d V=%d mA=%d diag=%s\r\n",
               fan_duty(), (unsigned long)fan_rpm(), fsm_state_name(), t / 100, (t < 0 ? -t : t) % 100,
               ton / 10, ton % 10, fsm_target_rpm(), fsm_faults(), alarm_is_active(),
               (int)power_mv(), (int)power_ma(), diag_name());
    return;
  }

  uint8_t flags = (uint8_t)((alarm_is_active() ? 0x01u : 0u) |
                  (HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin) ? 0x02u : 0u) |
                  (app_lcd_ok() ? 0u : 0x04u) |
                  (control_is_open_loop() ? 0x08u : 0u) |
                  (sup_reset_cause() == RESET_WATCHDOG ? 0x10u : 0u) |
                  (app_backup() ? 0x20u : 0u));
  add8(fsm_state());
  add8(fsm_faults());
  add16(signed16((app_backup() ? temp_backup_c() : temp_filt_c()) * 100.0f));   /* i16, 0.01 °C */
  add8((uint32_t)fsm_t_on_x2());                             /* 0.5 °C */
  add8(flags);
  add16((uint32_t)fsm_target_rpm());
  add16(fan_rpm());
  add16(fan_permille());
  add16(limit16(temp_vdda_mv()));
  send(MSG_TELEMETRY);
}

void comm_health(void)
{
  if (TELEMETRY_TEXT) return;
  const airflow_t *a = diag_airflow();
  float rpm = (float)fan_rpm();
  add16(limit16(power_mv()));                                /* mV */
  add16(limit16(power_ma() * 10.0f));                        /* 0.1 mA */
  add16(signed16(temp_chip_c() * 100.0f));                   /* i16, 0.01 °C */
  add16(signed16(temp_backup_c() * 100.0f));                 /* i16, 0.01 °C */
  add8(diag_code());
  add8((power_ok() ? 0x01u : 0u) | (curve()->learned ? 0x02u : 0u) | (app_backup() ? 0x04u : 0u) |
       (a->steady ? 0x08u : 0u) | (temp_backup_ready() ? 0x10u : 0u) | (learn_active() ? 0x20u : 0u));
  add16(rpm > 0.0f ? limit16(curve_duty(rpm) * 10.0f) : 0u); /* bu hız için öğrenilen duty, binde */
  add16(rpm > 0.0f ? limit16(curve_ma(rpm) * 10.0f) : 0u);   /* öğrenilen akım, 0.1 mA */
  add16(signed16(a->duty_dev * 100.0f));                     /* i16, 0.01 puan */
  add16(signed16(a->ma_dev * 10.0f));                        /* i16, %0.1 */
  add8(learn_progress());                                    /* 100 = öğrenme çalışmıyor */
  add8(learn_result());
  send(MSG_HEALTH);
}

void comm_curve(void)
{
  if (TELEMETRY_TEXT) return;
  const curve_t *c = curve();
  add8(0);                                                   /* 1. parça: duty (%) ve rpm */
  for (uint32_t i = 0; i < CURVE_N; i++) add8(curve_point[i]);
  for (uint32_t i = 0; i < CURVE_N; i++) add16(c->rpm[i]);
  send(MSG_CURVE);
  add8(1);                                                   /* 2. parça: akım (0.1 mA) ve sınırlar */
  for (uint32_t i = 0; i < CURVE_N; i++) add16(c->ma10[i]);
  add8(c->learned);
  add16(c->stop_pm); add16(c->start_pm); add16(c->tol_duty_pm); add16(c->tol_ma_pm);
  send(MSG_CURVE);
}

void comm_diag(void)
{
  if (TELEMETRY_TEXT) return;

  temp_stats_t s;
  uint16_t cpu, loop_max;
  temp_stats(&s);
  sup_stats(&cpu, &loop_max);
  add32(temp_ticks());
  add16(temp_missed());
  add8(sup_reset_cause());
  add8(app_lcd_frames());
  add16(deviation(s.period_min));                            /* i16, µs */
  add16(deviation(s.period_max));
  add16(loop_max);                                           /* µs */
  add16(cpu);                                                /* binde */
  add16(limit16((float)app_ui_latency_us() / 100.0f));       /* 0.1 ms */
  add16(limit16(s.input_mv * 10.0f));                        /* 0.1 mV */
  add16(limit16(s.ripple_mv * 10.0f));                       /* 0.1 mV */
  add16(limit16(s.spread_c * 100.0f));                       /* 0.01 °C */
  add16(proto_rejected());
  add16(control_detect_ms());                                /* ms */
  add16(FW_VERSION);
  send(MSG_DIAG);
}
