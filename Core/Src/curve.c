#include "curve.h"
#include <string.h>

/* Flash'ta 64 byte'lık kayıtlar arka arkaya eklenir, en sondaki geçerlidir. Silme gerekmediği
   için yazmak işlemciyi yalnız ~0.3 ms durdurur. Yer: son sektör (7), program buraya ulaşmaz. */
#ifndef STORE_BASE
#define STORE_BASE     0x08060000u
#define STORE_SECTOR   FLASH_SECTOR_7
#endif
#define STORE_RECORDS  2048u                 /* 128 KB */
#define REC_WORDS      16u
#define REC_MAGIC      0x314C4F43u           /* "COL1" */

typedef union {
  struct { uint32_t magic; curve_t c; } f;
  uint32_t w[REC_WORDS];                     /* son kelime: diğerlerinin kontrol toplamı */
} record_t;

const uint8_t curve_point[CURVE_N] = { 15, 20, 30, 40, 50, 60, 80, 100 };

/* Sizin fan: ARCTIC P12 Slim, 25.12.2026 ölçümü (50 % ara değer) */
#define MEASURED_25_12  { .rpm = { 335, 485, 770, 975, 1183, 1390, 1740, 2030 }, \
                          .stop_pm = 70, .start_pm = 130, .tol_duty_pm = 30, .tol_ma_pm = 120 }
static const curve_t measured = MEASURED_25_12;
static curve_t  now = MEASURED_25_12;
static uint32_t n_used;                      /* dolu kayıt sayısı = sıradaki boş yer */

static const uint32_t *slot(uint32_t i) { return (const uint32_t *)(uintptr_t)(STORE_BASE + i * REC_WORDS * 4u); }

static uint32_t checksum(const uint32_t *w)
{
  uint32_t h = 2166136261u;                  /* FNV-1a, kelime kelime */
  for (uint32_t i = 0; i < REC_WORDS - 1u; i++) h = (h ^ w[i]) * 16777619u;
  return h;
}

static uint8_t is_blank(const uint32_t *w)
{
  for (uint32_t i = 0; i < REC_WORDS; i++) if (w[i] != 0xFFFFFFFFu) return 0;
  return 1;
}

static uint8_t erase(void)
{
  FLASH_EraseInitTypeDef e = {0};
  uint32_t bad;
  e.TypeErase = FLASH_TYPEERASE_SECTORS;
  e.Sector = STORE_SECTOR;
  e.NbSectors = 1;
  e.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  HAL_FLASH_Unlock();
  HAL_StatusTypeDef s = HAL_FLASHEx_Erase(&e, &bad);
  HAL_FLASH_Lock();
  return s == HAL_OK;
}

void curve_default(curve_t *c) { *c = measured; }

void curve_init(void)
{
  now = measured;
  n_used = STORE_RECORDS;
  while (n_used > 0 && is_blank(slot(n_used - 1u))) n_used--;

  uint8_t found = 0;
  for (uint32_t i = n_used; i > 0 && !found; i--) {
    record_t r;
    memcpy(&r, slot(i - 1u), sizeof r);
    if (r.f.magic == REC_MAGIC && r.w[REC_WORDS - 1u] == checksum(r.w)) { now = r.f.c; found = 1; }
  }
  /* Yer bittiyse ya da sektörde başka bir şey varsa bir kez sil (1-2 s; fan bu sırada tam hızdadır) */
  if (n_used == STORE_RECORDS && erase()) {
    n_used = 0;
    if (found) { curve_t keep = now; curve_save(&keep); }
  }
}

const curve_t *curve(void) { return &now; }

uint8_t curve_save(const curve_t *c)
{
  record_t r;
  now = *c;
  if (n_used >= STORE_RECORDS) return 0;
  memset(&r, 0, sizeof r);
  r.f.magic = REC_MAGIC;
  r.f.c = now;
  r.w[REC_WORDS - 1u] = checksum(r.w);

  const uint32_t *dst = slot(n_used);
  uint8_t ok = 1;
  HAL_FLASH_Unlock();
  for (uint32_t i = 0; i < REC_WORDS && ok; i++)
    ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, (uint32_t)(uintptr_t)(dst + i), r.w[i]) == HAL_OK;
  HAL_FLASH_Lock();
  __HAL_FLASH_DATA_CACHE_DISABLE();          /* önbellekte eski (boş) hali kalmasın */
  __HAL_FLASH_DATA_CACHE_RESET();
  __HAL_FLASH_DATA_CACHE_ENABLE();
  n_used++;
  return ok && memcmp(dst, r.w, sizeof r) == 0;
}

static uint32_t first(void)                  /* fanın döndüğü ilk nokta */
{
  uint32_t i = 0;
  while (i < CURVE_N - 1u && now.rpm[i] == 0) i++;
  return i;
}

int curve_rpm_min(void) { return now.rpm[first()]; }
int curve_rpm_max(void) { return now.rpm[CURVE_N - 1u]; }

/* rpm'i içeren aralığı bulur; k: 0..1 aralık içindeki yer. Uçların dışında uca sabitlenir. */
static uint32_t locate(float rpm, float *k)
{
  uint32_t i = first();
  *k = 0.0f;
  if (rpm <= now.rpm[i]) return i;
  for (; i < CURVE_N - 1u; i++) {
    float a = now.rpm[i], b = now.rpm[i + 1u];
    if (rpm <= b) { *k = (b > a) ? (rpm - a) / (b - a) : 0.0f; return i; }
  }
  return CURVE_N - 1u;
}

float curve_duty(float rpm)
{
  float k;
  uint32_t i = locate(rpm, &k);
  float d = curve_point[i];
  return (k > 0.0f) ? d + k * (float)(curve_point[i + 1u] - curve_point[i]) : d;
}

float curve_ma(float rpm)
{
  float k;
  uint32_t i = locate(rpm, &k);
  if (now.ma10[i] == 0 || (k > 0.0f && now.ma10[i + 1u] == 0)) return 0.0f;
  float a = now.ma10[i];
  if (k > 0.0f) a += k * ((float)now.ma10[i + 1u] - a);
  return a / 10.0f;
}
