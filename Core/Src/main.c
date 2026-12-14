/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "lcd.h"
#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_BUF_LEN        200u  /* 100 sample çifti: [LM35, VREFINT] */
#define VREFINT_CAL_VALUE  (*(const uint16_t *)0x1FFF7A2AU)  /* 3.3 V'ta fabrika kalibrasyonu */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint16_t adc_buf[ADC_BUF_LEN];
static volatile float   t_raw_c, t_filt_c, vdda_mv;
static volatile uint8_t tick_flag, sensor_fault;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
    char buf[96];
    int n = snprintf(buf, sizeof buf, "SYSCLK = %lu Hz\r\n",
                     (unsigned long)HAL_RCC_GetSysClockFreq());
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, 100);

    /* I2C taramasi: cevap veren her adresi yaz */
    for (uint8_t addr = 1; addr < 128; addr++) {
      if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 2, 10) == HAL_OK) {
        n = snprintf(buf, sizeof buf, "I2C cihaz bulundu: 0x%02X\r\n", addr);
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, 100);
      }
    }

    /* LCD: baslat ve ilk yaziyi goster */
    lcd_init(&hi2c1, 0x27);
    lcd_set_cursor(0, 0);
    lcd_print("CoolLoop");
    lcd_set_cursor(0, 1);
    lcd_print("EEE461");

    /* Encoder sayaci */
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);

    /* Sicaklik olcumu: once ADC+DMA, sonra onu tetikleyen TIM3 */
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_BUF_LEN);
    HAL_TIM_Base_Start(&htim3);

    /* Buzzer: TIM3 kanal 2 PWM, baslangicta sessiz (CCR2 = 0) */
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	      if (tick_flag) {
	        tick_flag = 0;
	        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);

	        /* Encoder konumu: her centik 4 sayim */
	        int enc = (int16_t)__HAL_TIM_GET_COUNTER(&htim1) / 4;

	        /* Encoder butonu: 100 ms'de bir okunuyor, bounce'u zaten eler */
	        static uint8_t  sw_prev  = 1;
	        static uint16_t sw_count = 0;
	        uint8_t sw_now = (uint8_t)HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin);
	        if (sw_prev && !sw_now) sw_count++;
	        sw_prev = sw_now;

	        /* Buzzer testi: 1 s ot, 1 s sus (gecici) */
	        static uint8_t buz_div = 0, buz_state = 0;
	        if (++buz_div >= 10) {
	          buz_div = 0;
	          buz_state ^= 1;
	          __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, buz_state ? 500 : 0);
	        }

	        /* UART: her tick'te (10 Hz) */
	        int tr = (int)(t_raw_c * 100.0f);
	        int tf = (int)(t_filt_c * 100.0f);
	        int len = snprintf(buf, sizeof buf,
	                           "T=%d.%02d C  T_f=%d.%02d C  fault=%d  enc=%d  sw=%u  buz=%u\r\n",
	                           tr / 100, tr % 100, tf / 100, tf % 100,
	                           sensor_fault, enc, sw_count, buz_state);
	        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)len, 100);

	        /* LCD: 5 tick'te bir (500 ms) */
	        static uint8_t lcd_div = 0;
	        if (++lcd_div >= 5) {
	          lcd_div = 0;
	          char line[17];
	          int t10 = (int)(t_filt_c * 10.0f + 0.5f);
	          snprintf(line, sizeof line, "T:%3d.%dC        ", t10 / 10, t10 % 10);
	          lcd_set_cursor(0, 0);
	          lcd_print(line);
	          snprintf(line, sizeof line, "%-16s", sensor_fault ? "SENSOR FAULT" : "Sensor OK");
	          lcd_set_cursor(0, 1);
	          lcd_print(line);
	        }
	      }
	    }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 84;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1) return;

  HAL_GPIO_TogglePin(DEBUG_PIN_GPIO_Port, DEBUG_PIN_Pin);  /* 100 ms tick'i osiloskopla ölçmek için */

  uint32_t sum_t = 0, sum_v = 0;
  for (uint32_t i = 0; i < ADC_BUF_LEN; i += 2) {
    sum_t += adc_buf[i];       /* Rank 1: LM35 (PA0) */
    sum_v += adc_buf[i + 1];   /* Rank 2: VREFINT    */
  }

  float cal = (float)VREFINT_CAL_VALUE;
  vdda_mv = 3300.0f * cal * (ADC_BUF_LEN / 2) / (float)sum_v;
  t_raw_c = 330.0f * cal * (float)sum_t / ((float)sum_v * 4095.0f);

  static uint8_t first = 1;
  if (first) { t_filt_c = t_raw_c; first = 0; }
  else       { t_filt_c += 0.2f * (t_raw_c - t_filt_c); }  /* low-pass, katsayı 0.2 */

  static uint8_t bad_cnt = 0;                    /* 2–100 °C dışı, 1 s sürerse arıza */
  if (t_raw_c < 2.0f || t_raw_c > 100.0f) { if (bad_cnt < 10) bad_cnt++; }
  else bad_cnt = 0;
  sensor_fault = (bad_cnt >= 10);

  tick_flag = 1;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
