#ifndef STM32F411xE      /* yalnız bilgisayarda derlenir; CubeIDE kart derlemesinde bu dosyayı boş görür */
/* Sanal kart: firmware'in C kodu burada, gerçek donanım yerine modellerle çalışır.
   Zaman yalnız uyurken (__WFI), beklerken (HAL_Delay) ve I2C/UART gönderirken ilerler. */
#include "sim.h"
#include "adc.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "app.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

TIM_TypeDef sim_tim[6];
IWDG_TypeDef sim_iwdg;
RCC_TypeDef sim_rcc;
ADC_TypeDef sim_adc;
ADC_Common_TypeDef sim_adc_common;
uint32_t sim_flash[2048 * 16];
int sim_erases;
TIM_HandleTypeDef htim1 = { TIM1, 0 }, htim2 = { TIM2, HAL_TIM_ACTIVE_CHANNEL_3 }, htim3 = { TIM3, 0 }, htim4 = { TIM4, 0 };
ADC_HandleTypeDef hadc1 = { ADC1 };
I2C_HandleTypeDef hi2c1 = { 1 };
UART_HandleTypeDef huart2 = { USART2, &huart2, HAL_UART_STATE_READY };

sim_world_t W;
double   sim_rpm, sim_us;
uint32_t sim_i2c_bytes;
int      sim_buzzer_on;
jmp_buf  sim_reset_jmp;
void   (*sim_uart_out)(const uint8_t *p, int n);

/* ---------- Kesmeler ---------- */
static int irq_off, adc_pending, tach_pending, tx_pending, rx_pending, systick_pending;
static uint16_t *adc_buf;
static uint32_t  adc_len;
static double    adc_next = -1, tx_done = -1;
static uint8_t  *rx_ptr;
static uint8_t   rx_fifo[4096], rx_value;
static int       rx_n, rx_i;
static double    rx_next, pos, wdg_ms;
static int       wdg_on;

static void dispatch(void)
{
  if (irq_off) return;
  systick_pending = 0;
  if (tach_pending) { tach_pending = 0; HAL_TIM_IC_CaptureCallback(&htim2); }
  if (adc_pending)  { adc_pending = 0; HAL_ADC_ConvCpltCallback(&hadc1); }
  if (tx_pending)   { tx_pending = 0; HAL_UART_TxCpltCallback(&huart2); }
  if (rx_pending)   { rx_pending = 0; *rx_ptr = rx_value; huart2.RxState = HAL_UART_STATE_READY; HAL_UART_RxCpltCallback(&huart2); }
}

/* TIM5'in PWM input modu: yükselen kenarda periyot CCR2'ye, 1'de kalma süresi CCR1'e */
static void probe_edge(double period_us, double high_us)
{
  if (!(TIM5->CR1 & TIM_CR1_CEN)) return;
  TIM5->CCR2 = (uint32_t)(period_us * 84 + 0.5);
  TIM5->CCR1 = (uint32_t)(high_us * 84 + 0.5);
  if (TIM5->DIER & TIM_DIER_CC2IE) TIM5_IRQHandler();
}

/* ---------- Dış dünya ---------- */
double sim_fan_speed(double d, double rpm_now)          /* 25.12.2026 ölçümü */
{
  static const double D[] = { 7, 10, 15, 20, 30, 40, 60, 80, 100 };
  static const double N[] = { 0, 170, 335, 485, 770, 975, 1390, 1740, 2030 };
  if (d <= 7 || (rpm_now < 20 && d < 13)) return 0;
  for (int i = 1; i < 9; i++)
    if (d <= D[i]) return N[i - 1] + (d - D[i - 1]) * (N[i] - N[i - 1]) / (D[i] - D[i - 1]);
  return N[8];
}

/* Fanın akımı: dururken elektronik 5 mA çeker, dönerken hızın karesiyle artar. Sıkışınca koruma
   devresi 5.5 s'de bir 0.5 s kalkmayı dener. */
double sim_fan_ma(void)
{
  if (!W.fan_power || W.fan_unplugged) return 0;
  if (W.rotor_blocked && TIM4->CCR1 > 200) return fmod(sim_us / 1e6, 5.5) < 0.5 ? 180 : W.idle_ma;
  double x = sim_rpm / 2030.0;
  return W.idle_ma + 90 * x * x * W.air_ma;
}

static void fill_adc(void)
{
  for (uint32_t i = 0; i < adc_len; i += 2) {
    double mv = W.sensor_open ? 15.3 : W.temp_c * 10.0;
    mv += W.noise_mv * (2.0 * rand() / RAND_MAX - 1.0);
    double raw = mv / W.vdda_mv * 4095.0 + 0.5;
    adc_buf[i] = (uint16_t)(raw < 0 ? 0 : raw > 4095 ? 4095 : raw);
    adc_buf[i + 1] = (uint16_t)(VREFINT_CAL_VALUE * 3300.0 / W.vdda_mv + 0.5);
  }
}

static void advance(double us)
{
  while (us > 1e-9) {
    double dt = us > 100 ? 100 : us;
    if (adc_next > sim_us && adc_next - sim_us < dt) dt = adc_next - sim_us;     /* tick tam anında gelsin */
    double t0 = sim_us;
    us -= dt;
    sim_us += dt;
    TIM2->CNT = (uint32_t)(uint64_t)sim_us;
    if (floor(sim_us / 1000) != floor(t0 / 1000)) systick_pending = 1;

    /* Fan: birinci dereceden model; her turda 2 darbe */
    double duty = !W.fan_power || W.fan_unplugged ? 0 : W.pwm_open ? 100 : 100.0 * TIM4->CCR1 / 3360.0;
    double scale = W.fan_top / 2030.0;
    double want = W.fan_gain * W.air_rpm * scale * sim_fan_speed(duty, sim_rpm / scale);
    if (W.fan_power && !W.fan_unplugged) {
      if (duty < 5 && W.zero_rpm > 0) want = W.zero_rpm;
      if (want < W.floor_rpm) want = W.floor_rpm;
    }
    sim_rpm += (want - sim_rpm) * dt / (W.fan_tau_s * 1e6);
    static double t_on;
    if (duty < 5) t_on = sim_us + W.restart_s * 1e6;
    int asleep = W.restart_s > 0 && sim_us < t_on && W.floor_rpm <= 0 && W.zero_rpm <= 0;
    if (asleep && want > 0) sim_rpm -= want * dt / (W.fan_tau_s * 1e6);
    if (W.rotor_blocked || sim_rpm < 0) sim_rpm = 0;
    double step = sim_rpm / 60.0 * 2.0 * dt / 1e6;
    if (pos + step >= 1.0) {
      double t = t0 + dt * (1.0 - pos) / step;
      int alive = !W.tach_open && !W.fan_unplugged && W.fan_power && !asleep;   /* elektriksiz fan tach vermez */
      if (alive) { TIM2->CCR3 = (uint32_t)(uint64_t)t; tach_pending = 1; }
      static double t_edge;
      if (W.probe == 2 && alive) probe_edge(t - t_edge, (t - t_edge) / 2);
      t_edge = t;
      pos += step - 1.0;
    } else pos += step;

    if (ADC1->CR2 & ADC_CR2_JSWSTART) {                 /* iç sıcaklık sensörü: 4 ölçüm */
      ADC1->CR2 &= ~ADC_CR2_JSWSTART;
      double raw = (959 + (W.chip_c - 30) * (1207 - 959) / 80.0) * 3300.0 / W.vdda_mv;
      for (int k = 0; k < 4; k++) (&ADC1->JDR1)[k] = (uint32_t)(raw + (double)rand() / RAND_MAX);
      ADC1->SR |= ADC_SR_JEOC;
    }
    if (adc_next >= 0 && sim_us >= adc_next) { adc_next += 100000; fill_adc(); adc_pending = 1; }
    if (tx_done >= 0 && sim_us >= tx_done) { tx_done = -1; if (!W.uart_no_dma_irq) tx_pending = 1; }
    if (rx_i < rx_n && sim_us >= rx_next && !rx_pending && huart2.RxState != HAL_UART_STATE_READY) {
      rx_value = rx_fifo[rx_i++];
      rx_next = sim_us + 87;
      rx_pending = 1;
      if (rx_i == rx_n) rx_i = rx_n = 0;
    }
    sim_buzzer_on = TIM3->CCR2 > 0;
    if (W.probe == 1 && TIM4->CCR1 > 0 && TIM4->CCR1 < 3360)
      for (int k = (int)(floor(sim_us / 40) - floor(t0 / 40)); k > 0; k--) probe_edge(40, TIM4->CCR1 / 84.0);

    /* Watchdog */
    if (IWDG->KR == 0xAAAAu) { IWDG->KR = 0; wdg_on = 1; wdg_ms = 0; }
    else if (wdg_on && (wdg_ms += dt / 1000) > W.wdg_timeout_ms) longjmp(sim_reset_jmp, 1);

    dispatch();
  }
}

/* ---------- Çekirdek ---------- */
void sim_disable_irq(void) { irq_off = 1; }
void sim_enable_irq(void)  { irq_off = 0; dispatch(); }
void sim_nop(void)         { advance(100); }
void sim_wfi(void)
{
  do {
    double dt = (adc_next > sim_us && adc_next - sim_us < 100) ? adc_next - sim_us : 100;
    advance(dt);
  } while (!(systick_pending || adc_pending || tach_pending || tx_pending || rx_pending));
}
uint32_t HAL_GetTick(void) { return (uint32_t)(sim_us / 1000); }
void     HAL_Delay(uint32_t ms) { advance((ms + 1) * 1000.0); }
uint32_t HAL_RCC_GetSysClockFreq(void) { return 84000000u; }
void HAL_NVIC_SetPriority(IRQn_Type n, uint32_t p, uint32_t s) { (void)n; (void)p; (void)s; }
void HAL_NVIC_EnableIRQ(IRQn_Type n)       { (void)n; }
void HAL_NVIC_DisableIRQ(IRQn_Type n)      { (void)n; }
void HAL_NVIC_ClearPendingIRQ(IRQn_Type n) { (void)n; }

/* ---------- GPIO, TIM, ADC ---------- */
int  HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin) { (void)port; return pin == SIM_KEY ? W.key : W.blue; }
void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin)
{
  static double rise;
  static int level;
  (void)port;
  if (pin != SIM_DEBUG) return;
  level = !level;
  if (level && W.probe == 3) probe_edge(sim_us - rise, 100000);
  if (level) rise = sim_us;
}
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init) { (void)port; (void)init; }
void HAL_GPIO_DeInit(GPIO_TypeDef *port, uint32_t pin) { (void)port; (void)pin; }
HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *h) { if (h == &htim3) adc_next = sim_us + 100000; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch) { (void)h; (void)ch; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *h, uint32_t ch) { (void)h; (void)ch; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *h, uint32_t ch) { (void)h; (void)ch; return HAL_OK; }
uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *h, uint32_t ch) { (void)ch; return h->Instance->CCR3; }
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *h, uint32_t *buf, uint32_t n) { (void)h; adc_buf = (uint16_t *)buf; adc_len = n; return HAL_OK; }

/* ---------- LCD: PCF8574 + HD44780 ---------- */
static struct { int bits8, half, hi, addr, on; char ram[2][40]; double busy; uint8_t port; } L;
static uint8_t lcd_was;

static void lcd_power_on(void)
{
  memset(&L, 0, sizeof L);
  L.bits8 = 1;
  L.port = 0xFF;                                        /* PCF8574 açılışta bütün uçları 1 tutar */
  memset(L.ram, ' ', sizeof L.ram);
}

static void lcd_exec(int v, int rs)
{
  if (sim_us < L.busy) return;                          /* LCD meşgulken gelen kaybolur */
  L.busy = sim_us + 50;
  if (rs) {
    int row = L.addr >= 0x40, col = L.addr & 0x3F;
    if (col < 40) L.ram[row][col] = (char)v;
    L.addr = (L.addr + 1) & 0x7F;
  }
  else if (v & 0x80) L.addr = v & 0x7F;
  else if (v & 0x40) { }
  else if (v & 0x20) { L.bits8 = (v & 0x10) != 0; L.half = 0; }
  else if (v & 0x10) { }
  else if (v & 0x08) L.on = (v & 0x04) != 0;
  else if (v & 0x04) { }
  else if (v & 0x02) { L.addr = 0; L.busy = sim_us + 1600; }
  else if (v & 0x01) { memset(L.ram, ' ', sizeof L.ram); L.addr = 0; L.busy = sim_us + 1600; }
}

static void lcd_port(uint8_t p)
{
  if ((L.port & 0x04) && !(p & 0x04) && !(L.port & 0x02)) {   /* EN düştü, yazma */
    int nib = L.port >> 4, rs = L.port & 1;
    if (L.bits8) lcd_exec(nib << 4, rs);
    else if (!L.half) { L.hi = nib; L.half = 1; }
    else { L.half = 0; lcd_exec((L.hi << 4) | nib, rs); }
  }
  L.port = p;
}

static int lcd_here(void)
{
  if (W.lcd_connected && !lcd_was) lcd_power_on();
  lcd_was = W.lcd_connected;
  if (!W.lcd_connected && !W.ina) advance(25000);       /* pull-up'lar da gitti: HAL BUSY bekler */
  return W.lcd_connected;
}

/* ---------- Akım modülü ---------- */
static uint16_t ina_config;
static int ina_reg(uint16_t reg)
{
  double mv = W.fan_power ? 12100 : 0, ma = sim_fan_ma() * (W.ina_reversed ? -1 : 1);
  int s = 0, b = 0;
  if (reg == 0) return ina_config;
  if (W.ina == 219)  { s = (int)lround(ma / 0.1);          b = (int)lround(mv / 4.0) << 3 | 2; }
  if (W.ina == 226)  { s = (int)lround(ma / 0.025);        b = (int)lround(mv / 1.25); }
  if (W.ina == 3221) { s = (int)lround(ma / 0.4) * 8;      b = (int)lround(mv / 8.0) << 3; }
  if (W.ina != 219 && reg == 0xFE) return 0x5449;
  if (W.ina != 219 && reg == 0xFF) return W.ina == 226 ? 0x2260 : 0x3220;
  return reg == 1 ? s : reg == 2 ? b : 0;
}

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h, uint16_t addr, uint16_t reg, uint16_t size, uint8_t *p, uint16_t n, uint32_t timeout)
{
  (void)h; (void)size; (void)timeout;
  if (!W.ina || addr != (0x40 << 1) || n != 2) { advance(110); return HAL_ERROR; }
  int v = ina_reg(reg);
  p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v;
  advance(110 + 5 * 90);
  return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h, uint16_t addr, uint16_t reg, uint16_t size, uint8_t *p, uint16_t n, uint32_t timeout)
{
  (void)h; (void)size; (void)timeout;
  if (!W.ina || addr != (0x40 << 1) || n != 2 || reg != 0) { advance(110); return HAL_ERROR; }
  ina_config = (uint16_t)(p[0] << 8 | p[1]);
  advance(110 + 3 * 90);
  return HAL_OK;
}

/* ---------- Flash: yalnız 1'ler 0 yapılabilir, silmek bütün sektörü 1 yapar ---------- */
HAL_StatusTypeDef HAL_FLASH_Unlock(void) { return HAL_OK; }
HAL_StatusTypeDef HAL_FLASH_Lock(void)   { return HAL_OK; }
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *bad)
{
  (void)bad;
  if (e->Sector != 7 || e->NbSectors != 1) return HAL_ERROR;
  advance(1200000);                                     /* 128 KB yaklaşık 1 s; işlemci bu sırada durur */
  memset(sim_flash, 0xFF, sizeof sim_flash);
  sim_erases++;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uintptr_t addr, uint64_t data)
{
  uintptr_t off = addr - (uintptr_t)(uint32_t)(uintptr_t)sim_flash;
  (void)type;
  if (off >= sizeof sim_flash || off % 4) return HAL_ERROR;
  sim_flash[off / 4] &= (uint32_t)data;
  advance(16);
  return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *h, uint16_t addr, uint32_t trials, uint32_t timeout)
{
  (void)h; (void)trials; (void)timeout;
  if (addr == (0x40 << 1)) {
    if (!W.ina && !W.lcd_connected) advance(25000);
    advance(110);
    return W.ina ? HAL_OK : HAL_ERROR;
  }
  if (!lcd_here() || addr != (0x27 << 1)) return HAL_ERROR;
  advance(110);
  return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *h, uint16_t addr, uint8_t *p, uint16_t n, uint32_t timeout)
{
  (void)h; (void)timeout;
  if (!lcd_here() || addr != (0x27 << 1)) return HAL_ERROR;
  advance(110);
  for (int i = 0; i < n; i++) {
    advance(90);                                        /* 100 kHz'te byte başına 9 bit */
    if (!W.lcd_connected) return HAL_ERROR;
    lcd_port(p[i]);
    sim_i2c_bytes++;
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *h) { (void)h; return HAL_OK; }
void MX_I2C1_Init(void) {}

const char *sim_lcd(int row)
{
  static char s[2][17];
  memcpy(s[row], L.ram[row], 16);
  s[row][16] = 0;
  return L.on && W.lcd_connected ? s[row] : "(kapali)";
}

void sim_stop_adc(void) { adc_next = -1; }

void sim_lcd_scramble(void)
{
  L.half = !L.half; L.hi = 5;
  for (int r = 0; r < 2; r++) for (int c = 0; c < 16; c++) L.ram[r][c] = (char)('A' + rand() % 26);
}

/* ---------- UART ---------- */
static void uart_out(const uint8_t *p, int n) { if (sim_uart_out) sim_uart_out(p, n); }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, uint8_t *p, uint16_t n, uint32_t t) { (void)h; (void)t; uart_out(p, n); advance(n * 87.0); return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h, uint8_t *p, uint16_t n) { (void)h; uart_out(p, n); tx_done = sim_us + n * 87.0; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *p, uint16_t n) { (void)n; rx_ptr = p; h->RxState = 0x22; return HAL_OK; }

void sim_uart_in(const uint8_t *p, int n)
{
  if (rx_n + n > (int)sizeof rx_fifo) return;
  memcpy(rx_fifo + rx_n, p, (size_t)n);
  rx_n += n;
}

/* ---------- Çalıştırma ---------- */
void sim_turn(int counts) { TIM1->CNT = (uint16_t)(TIM1->CNT + (uint32_t)counts); }

void sim_init(void)
{
  W = (sim_world_t){ .temp_c = 24, .vdda_mv = 3300, .fan_power = 1, .fan_tau_s = 1.2, .fan_gain = 1, .lcd_connected = 1,
                     .key = 1, .blue = 1, .wdg_timeout_ms = 1000, .air_rpm = 1, .air_ma = 1, .chip_c = 31, .idle_ma = 5, .fan_top = 2030, .restart_s = 0.7 };
  memset(sim_flash, 0xFF, sizeof sim_flash);
  RCC->CSR = RCC_CSR_PORRSTF | RCC_CSR_PINRSTF;
  srand(1);
}

void sim_advance(double ms) { advance(ms * 1000); }

void sim_run(double ms)
{
  double end = sim_us + ms * 1000;
  while (sim_us < end) app_loop();
}
#endif
