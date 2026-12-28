/* Sanal kart: zaman, fan, sıcaklık, LCD, UART, encoder, watchdog */
#ifndef SIM_H
#define SIM_H

#include <setjmp.h>
#include <stdint.h>

/* Testin değiştirdiği dış dünya */
typedef struct {
  double   temp_c;           /* LM35'in gördüğü sıcaklık */
  double   noise_mv;         /* A0'daki rastgele gürültü, tepe değeri */
  double   vdda_mv;          /* kartın besleme gerilimi */
  uint8_t  sensor_open;      /* 1 = OUT kablosu çıkık (100 kΩ hattı 15 mV'a çeker) */
  uint8_t  tach_open;        /* 1 = tach kablosu çıkık */
  uint8_t  fan_unplugged;    /* 1 = fanın bütün kabloları çıkık */
  uint8_t  pwm_open;         /* 1 = PWM kablosu çıkık: fan hep tam hızda */
  uint16_t ina;              /* takılı akım modülü: 0 yok, 219, 226, 3221 */
  uint8_t  ina_reversed;     /* 1 = VIN+ ve VIN- ters */
  double   air_rpm, air_ma;  /* hava yolu etkisi: aynı duty'de hız ve akım çarpanı (1 = açık) */
  double   chip_c;           /* işlemcinin sıcaklığı */
  double   idle_ma;          /* dururken elektroniğin çektiği akım */
  double   fan_top;          /* fanın en yüksek hızı (2030 = sizin fan) */
  double   floor_rpm;        /* durmayan fan: hız bunun altına inmez */
  double   zero_rpm;         /* bazı fanlar duty %5'in altındayken bu hıza çıkar */
  uint8_t  rotor_blocked;
  uint8_t  fan_power;        /* 12 V var mı */
  double   restart_s;        /* kapatılan fanın motoru yeniden açılınca bu kadar bekler; kapalıyken tach susar (28.12 kaydı) */
  double   fan_tau_s;        /* fanın zaman sabiti */
  double   fan_gain;         /* 1 = ölçülen fan; 0.85 = %15 zayıf */
  uint8_t  lcd_connected;
  uint8_t  key, blue;        /* 1 = bırakılmış */
  uint8_t  probe;            /* A1'e takılı hat: 0 boş, 1 PWM (12. satır), 2 tach (10. satır), 3 D4 */
  uint8_t  uart_no_dma_irq;  /* 1 = DMA bitti kesmesi hiç gelmez */
  double   wdg_timeout_ms;
} sim_world_t;
extern sim_world_t W;

/* Testin baktığı sonuçlar */
extern double   sim_rpm;                 /* fanın gerçek hızı */
extern double   sim_us;                  /* açılıştan beri geçen süre, µs */
extern uint32_t sim_i2c_bytes;
extern int      sim_buzzer_on;           /* TIM3 CCR2 > 0 */
extern jmp_buf  sim_reset_jmp;           /* watchdog reset'inde buraya atlar */
extern int      sim_erases;              /* Flash kaç kez silindi */
double sim_fan_ma(void);                 /* fanın o an çektiği akım */

void sim_init(void);
void sim_advance(double ms);             /* yalnız zamanı ilerletir (app_loop çalışmaz) */
void sim_run(double ms);                 /* app_loop'u bu kadar süre çalıştırır */
void sim_turn(int counts);               /* encoder sayımı */
const char *sim_lcd(int row);            /* ekranda yazan 16 karakter */
void sim_stop_adc(void);                 /* ADC/DMA durdu: kontrol tick'i gelmez */
void sim_lcd_scramble(void);             /* yarım byte sırasını ve yazıyı boz (parazit) */

/* UART: kartın gönderdiği byte'lar out'a, karta gidecekler sim_uart_in ile */
extern void (*sim_uart_out)(const uint8_t *p, int n);
void sim_uart_in(const uint8_t *p, int n);

double sim_fan_speed(double duty_pct, double rpm_now);   /* ölçülen tablodan kararlı hız */

#endif
