#include "supervisor.h"
#include "micros.h"

static uint8_t  alive;                 /* bu dönemde çalışan görevler */
static uint8_t  cause;
static uint32_t t_wake;                /* ana döngünün uyandığı an, µs */
static uint32_t t_stats;               /* istatistiğin başladığı an */
static uint32_t sleep_us, busy_max;

/* IWDG: LSI (~32 kHz) / 64 = 500 Hz, 500 adım = ~1 s (LSI toleransıyla 0.7-1.9 s).
   Bir kez başlayınca reset'e kadar durmaz. */
static void watchdog_start(void)
{
  __HAL_DBGMCU_FREEZE_IWDG();          /* debugger durdurunca watchdog da dursun */
  IWDG->KR  = 0xCCCCu;                 /* başlat */
  IWDG->KR  = 0x5555u;                 /* ayar yazma izni */
  IWDG->PR  = IWDG_PR_PR_2;            /* / 64 */
  IWDG->RLR = 499u;
  while (IWDG->SR != 0u) {}            /* ayarlar yerleşsin (birkaç ms) */
  IWDG->KR  = 0xAAAAu;                 /* yenile */
}

void sup_init(void)
{
  uint32_t f = RCC->CSR;
  if      (f & RCC_CSR_IWDGRSTF) cause = RESET_WATCHDOG;     /* önce bu: pin biti de birlikte yanar */
  else if (f & RCC_CSR_SFTRSTF)  cause = RESET_SOFTWARE;
  else if (f & RCC_CSR_PORRSTF)  cause = RESET_POWER_ON;
  else if (f & RCC_CSR_PINRSTF)  cause = RESET_BUTTON;
  else                           cause = RESET_OTHER;
  RCC->CSR |= RCC_CSR_RMVF;                                  /* bayrakları sil */

  t_wake = t_stats = micros();
  watchdog_start();
}

void sup_checkin(uint8_t task) { alive |= task; }

void sup_end_of_loop(void)
{
  if ((alive & SUP_ALL) == SUP_ALL) {
    IWDG->KR = 0xAAAAu;
    alive = 0;
  }

  uint32_t t0 = micros();
  if (t0 - t_wake > busy_max) busy_max = t0 - t_wake;

  /* Sleep: bir sonraki kesmeye kadar (en geç 1 ms, SysTick). Kesmeler kapalıyken de
     uyandırır; kesme işlevi __enable_irq() ile, uyanma anı ölçüldükten sonra çalışır. */
  __disable_irq();
  __DSB();
  __WFI();
  t_wake = micros();
  __enable_irq();
  sleep_us += t_wake - t0;
}

uint8_t sup_reset_cause(void) { return cause; }

const char *sup_reset_name(void)
{
  static const char *const names[] = { "other", "power-on", "reset pin", "software", "watchdog" };
  return names[cause];
}

void sup_stats(uint16_t *cpu_permille, uint16_t *loop_max_us)
{
  uint32_t now = micros(), total = now - t_stats;
  uint32_t busy = (sleep_us < total) ? total - sleep_us : 0u;
  *cpu_permille = total ? (uint16_t)((uint64_t)busy * 1000u / total) : 0u;
  *loop_max_us  = (busy_max > 0xFFFFu) ? 0xFFFFu : (uint16_t)busy_max;
  t_stats = now; sleep_us = 0; busy_max = 0;
}
