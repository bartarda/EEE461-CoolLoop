/* Bilgisayarda test için küçük HAL taklidi. Gerçek HAL'in yalnız kullanılan kısmı;
   işlevleri sim.c'deki sanal kart yerine getirir. */
#ifndef MAIN_H
#define MAIN_H

#include <stddef.h>
#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;

/* ---- Register'lar ---- */
typedef struct { volatile uint32_t CR1, SMCR, DIER, SR, EGR, CCMR1, CCER, CNT, PSC, ARR, CCR1, CCR2, CCR3; } TIM_TypeDef;
typedef struct { volatile uint32_t KR, PR, RLR, SR; } IWDG_TypeDef;
typedef struct { volatile uint32_t CSR; } RCC_TypeDef;
extern TIM_TypeDef sim_tim[6];
extern IWDG_TypeDef sim_iwdg;
extern RCC_TypeDef sim_rcc;
#define TIM1 (&sim_tim[1])
#define TIM2 (&sim_tim[2])
#define TIM3 (&sim_tim[3])
#define TIM4 (&sim_tim[4])
#define TIM5 (&sim_tim[5])
#define IWDG (&sim_iwdg)
#define RCC  (&sim_rcc)
#define IWDG_PR_PR_2        0x4u
#define RCC_CSR_RMVF        (1u << 24)
#define RCC_CSR_PINRSTF     (1u << 26)
#define RCC_CSR_PORRSTF     (1u << 27)
#define RCC_CSR_SFTRSTF     (1u << 28)
#define RCC_CSR_IWDGRSTF    (1u << 29)
#define TIM_CCMR1_CC1S_1    (2u << 0)
#define TIM_CCMR1_CC2S_0    (1u << 8)
#define TIM_CCMR1_IC2F_Pos  12u
#define TIM_CCER_CC1E       (1u << 0)
#define TIM_CCER_CC1P       (1u << 1)
#define TIM_CCER_CC2E       (1u << 4)
#define TIM_SMCR_SMS_2      (4u << 0)
#define TIM_SMCR_TS_1       (2u << 4)
#define TIM_SMCR_TS_2       (4u << 4)
#define TIM_EGR_UG          1u
#define TIM_DIER_CC2IE      (1u << 2)
#define TIM_CR1_CEN         1u

/* ---- Çekirdek ---- */
void sim_disable_irq(void);
void sim_enable_irq(void);
void sim_wfi(void);
void sim_nop(void);
#define __disable_irq()  sim_disable_irq()
#define __enable_irq()   sim_enable_irq()
#define __WFI()          sim_wfi()
#define __NOP()          sim_nop()
#define __DSB()          ((void)0)
#define __HAL_DBGMCU_FREEZE_IWDG()    ((void)0)
#define __HAL_RCC_GPIOA_CLK_ENABLE()  ((void)0)
#define __HAL_RCC_TIM5_CLK_ENABLE()   ((void)0)
typedef enum { TIM5_IRQn = 50 } IRQn_Type;
void HAL_NVIC_SetPriority(IRQn_Type n, uint32_t p, uint32_t s);
void HAL_NVIC_EnableIRQ(IRQn_Type n);
void HAL_NVIC_DisableIRQ(IRQn_Type n);
void HAL_NVIC_ClearPendingIRQ(IRQn_Type n);
void TIM5_IRQHandler(void);
uint32_t HAL_GetTick(void);
void     HAL_Delay(uint32_t ms);
uint32_t HAL_RCC_GetSysClockFreq(void);

/* ---- GPIO ---- */
typedef struct { int unused; } GPIO_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
#define GPIOA ((GPIO_TypeDef *)0)
#define GPIOB ((GPIO_TypeDef *)0)
#define GPIO_PIN_1            0x0002u
#define GPIO_PIN_10           0x0400u
#define GPIO_MODE_AF_PP       2u
#define GPIO_PULLUP           1u
#define GPIO_SPEED_FREQ_LOW   0u
#define GPIO_AF1_TIM2         1u
#define GPIO_AF2_TIM5         2u
enum { SIM_LD2 = 1, SIM_DEBUG, SIM_KEY, SIM_BLUE };
#define LD2_GPIO_Port         GPIOA
#define LD2_Pin               SIM_LD2
#define DEBUG_PIN_GPIO_Port   GPIOA
#define DEBUG_PIN_Pin         SIM_DEBUG
#define ENC_SW_GPIO_Port      GPIOA
#define ENC_SW_Pin            SIM_KEY
#define B1_GPIO_Port          GPIOA
#define B1_Pin                SIM_BLUE
int  HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin);
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
void HAL_GPIO_DeInit(GPIO_TypeDef *port, uint32_t pin);

/* ---- TIM ---- */
#define TIM_CHANNEL_1    0x00u
#define TIM_CHANNEL_2    0x04u
#define TIM_CHANNEL_3    0x08u
#define TIM_CHANNEL_ALL  0x3Cu
#define HAL_TIM_ACTIVE_CHANNEL_3  4
typedef struct { TIM_TypeDef *Instance; int Channel; } TIM_HandleTypeDef;
#define __HAL_TIM_GET_COUNTER(h)       ((h)->Instance->CNT)
#define __HAL_TIM_SET_COMPARE(h, c, v) (*((c) == TIM_CHANNEL_1 ? &(h)->Instance->CCR1 : &(h)->Instance->CCR2) = (v))
HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *h);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch);
HAL_StatusTypeDef HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *h, uint32_t ch);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *h, uint32_t ch);
uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *h, uint32_t ch);
void     HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *h);

/* ---- ADC ---- */
typedef struct { volatile uint32_t SR, CR2, SMPR1, JSQR, JDR1, JDR2, JDR3, JDR4; } ADC_TypeDef;
typedef struct { volatile uint32_t CCR; } ADC_Common_TypeDef;
extern ADC_TypeDef sim_adc;
extern ADC_Common_TypeDef sim_adc_common;
#define ADC1                (&sim_adc)
#define ADC1_COMMON         (&sim_adc_common)
#define ADC_CCR_TSVREFE     (1u << 23)
#define ADC_SMPR1_SMP18     (7u << 24)
#define ADC_JSQR_JL_Pos     20u
#define ADC_SR_JEOC         (1u << 2)
#define ADC_CR2_JSWSTART    (1u << 22)
#define TS_CAL1_VALUE       959u
#define TS_CAL2_VALUE       1207u
typedef struct { ADC_TypeDef *Instance; } ADC_HandleTypeDef;
#define VREFINT_CAL_VALUE 1500u
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *h, uint32_t *buf, uint32_t n);
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h);

/* ---- I2C ---- */
typedef struct { int Instance; } I2C_HandleTypeDef;
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *h, uint16_t addr, uint32_t trials, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *h, uint16_t addr, uint8_t *p, uint16_t n, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *h);
#define I2C_MEMADD_SIZE_8BIT 1u
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h, uint16_t addr, uint16_t reg, uint16_t size, uint8_t *p, uint16_t n, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h, uint16_t addr, uint16_t reg, uint16_t size, uint8_t *p, uint16_t n, uint32_t timeout);

/* ---- Flash: son sektör bilgisayarın belleğinde ---- */
extern uint32_t sim_flash[2048 * 16];
#define STORE_BASE ((uintptr_t)sim_flash)
#define STORE_SECTOR 7u
typedef struct { uint32_t TypeErase, Banks, Sector, NbSectors, VoltageRange; } FLASH_EraseInitTypeDef;
#define FLASH_TYPEERASE_SECTORS 0u
#define FLASH_VOLTAGE_RANGE_3   2u
#define FLASH_TYPEPROGRAM_WORD  2u
#define __HAL_FLASH_DATA_CACHE_DISABLE() ((void)0)
#define __HAL_FLASH_DATA_CACHE_RESET()   ((void)0)
#define __HAL_FLASH_DATA_CACHE_ENABLE()  ((void)0)
HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASH_Lock(void);
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *bad);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uintptr_t addr, uint64_t data);

/* ---- UART ---- */
#define USART2 2
#define HAL_UART_STATE_READY 0x20
typedef struct { int Instance; void *hdmatx; int RxState; } UART_HandleTypeDef;
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, uint8_t *p, uint16_t n, uint32_t timeout);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h, uint8_t *p, uint16_t n);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *p, uint16_t n);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *h);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h);

#endif
