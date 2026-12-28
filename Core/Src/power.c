#include "power.h"
#include "i2c.h"

#define ADDR        (0x40u << 1)
#define TIMEOUT_MS  5u
#define RETRY       25u                /* modül yokken 25 x 200 ms = 5 s'de bir ara */
#define MAX_ERRORS  3u

#define REG_CONFIG  0x00u
#define REG_SHUNT   0x01u
#define REG_BUS     0x02u
#define REG_MAKER   0xFEu              /* INA226 ve INA3221'de 0x5449 ("TI"), INA219'da yok */
#define REG_DIE     0xFFu

typedef struct {
  uint16_t config;                     /* sürekli ölçüm, ~100-140 ms ortalama */
  uint8_t  shunt_shift, bus_shift;
  float    ma_lsb, mv_lsb;             /* şönt 0.1 ohm için */
} chip_t;

static const chip_t ina219  = { 0x0FFF, 0, 3, 0.1f,   4.0f  };   /* 16 V, ±800 mA, 128 örnek */
static const chip_t ina226  = { 0x4537, 0, 0, 0.025f, 1.25f };
static const chip_t ina3221 = { 0x4727, 3, 3, 0.4f,   8.0f  };   /* yalnız 1. kanal */

static const chip_t *chip;             /* 0 = modül yok */
static uint8_t wait, errors;
static float   mv, ma;

static uint8_t read16(uint8_t reg, int16_t *v)
{
  uint8_t b[2];
  if (HAL_I2C_Mem_Read(&hi2c1, ADDR, reg, I2C_MEMADD_SIZE_8BIT, b, 2, TIMEOUT_MS) != HAL_OK) return 0;
  *v = (int16_t)(uint16_t)((b[0] << 8) | b[1]);
  return 1;
}

static uint8_t connect(void)
{
  int16_t id;
  if (HAL_I2C_IsDeviceReady(&hi2c1, ADDR, 1, 2) != HAL_OK) return 0;
  const chip_t *c = &ina219;
  if (read16(REG_MAKER, &id) && id == 0x5449 && read16(REG_DIE, &id))
    c = ((uint16_t)id == 0x3220u) ? &ina3221 : &ina226;
  uint8_t b[2] = { (uint8_t)(c->config >> 8), (uint8_t)c->config };
  if (HAL_I2C_Mem_Write(&hi2c1, ADDR, REG_CONFIG, I2C_MEMADD_SIZE_8BIT, b, 2, TIMEOUT_MS) != HAL_OK) return 0;
  chip = c;
  errors = 0;
  return 1;
}

void power_task(void)
{
  if (!chip) {
    if (wait) { wait--; return; }
    if (!connect()) wait = RETRY - 1u;
    return;                            /* ilk ölçüm bir sonraki turda hazır olur */
  }
  int16_t s, b;
  if (!read16(REG_SHUNT, &s) || !read16(REG_BUS, &b)) {
    if (++errors >= MAX_ERRORS) { chip = 0; mv = 0; ma = 0; wait = RETRY - 1u; }
    return;
  }
  errors = 0;
  float i = (float)(s >> chip->shunt_shift) * chip->ma_lsb;
  ma = (i < 0.0f) ? -i : i;            /* VIN+ ve VIN- ters bağlansa da doğru çıksın */
  mv = (float)((uint16_t)b >> chip->bus_shift) * chip->mv_lsb;
}

uint8_t power_ok(void) { return chip != 0; }
float   power_mv(void) { return mv; }
float   power_ma(void) { return ma; }
