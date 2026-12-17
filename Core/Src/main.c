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
#include "iwdg.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "mpu9250.h"
#include "usbd_cdc_if.h"
#include <math.h>
#include "servo.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static MPU9250_t imu;
static uint8_t imu_fault = 0U;
static uint8_t imu_err_count = 0U;
static char usb_tx_buf[128];

static Servo_t servo_roll;
static Servo_t servo_pitch;
static volatile uint8_t tim6_tick_flag = 0U;

#define ADC_DMA_BUF_LEN  (16U)
static volatile uint16_t adc_dma_buf[ADC_DMA_BUF_LEN];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define RAD_TO_DEG    (57.2957795f)
#define COMP_ALPHA    (0.98f)

static float roll_deg = 0.0f;
static float pitch_deg = 0.0f;

static void update_complementary_filter(const MPU9250_t *s, float dt)
{
  float roll_acc  = atan2f(s->ay_g, s->az_g) * RAD_TO_DEG;
  float pitch_acc = atan2f(-s->ax_g, sqrtf((s->ay_g * s->ay_g) + (s->az_g * s->az_g))) * RAD_TO_DEG;

  roll_deg  = COMP_ALPHA * (roll_deg  + (s->gx_dps * dt)) + ((1.0f - COMP_ALPHA) * roll_acc);
  pitch_deg = COMP_ALPHA * (pitch_deg + (s->gy_dps * dt)) + ((1.0f - COMP_ALPHA) * pitch_acc);
}

static float pot_gain = 1.0f;

static float read_pot_gain(void)
{
  uint32_t sum = 0U;
  for (uint32_t i = 0U; i < ADC_DMA_BUF_LEN; i++)
  {
    sum += adc_dma_buf[i];
  }

  float avg_raw = (float)sum / (float)ADC_DMA_BUF_LEN;
  float target_gain = (avg_raw / 4095.0f) * 1.5f; /* 0.00 .. 1.50 */

  /* Hafif EMA filtresi ile yumusak gecis */
  pot_gain = (0.85f * pot_gain) + (0.15f * target_gain);
  return pot_gain;
}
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
  MX_I2C3_Init();
  MX_IWDG_Init();
  MX_TIM3_Init();
  MX_TIM6_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET)
    {
      /* Son acilis IWDG Watchdog reseti yuzunden oldu -> Turuncu LED yak */
      HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_SET);
    }
    else
    {
      HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
    }
    /* Bayraklari temizlemezsen normal resetlerde de yanik kalir */
    __HAL_RCC_CLEAR_RESET_FLAGS();

  HAL_IWDG_Refresh(&hiwdg);

    /* Servolari baslat ve guvenli merkez (0 deg / 1500 us) konumuna al */
      Servo_Init(&servo_roll,  &htim3, TIM_CHANNEL_3, 1, 0.0f);  /* PB0: Roll  */
      Servo_Init(&servo_pitch, &htim3, TIM_CHANNEL_4, 1, 0.0f);  /* PB1: Pitch */

    if (MPU9250_Init(&imu, &hi2c3) == MPU9250_OK)
    {
      HAL_IWDG_Refresh(&hiwdg);

      if (MPU9250_CalibrateGyro(&imu, 100U) == MPU9250_OK)
      {
        imu_fault = 0U;
      }
      else
      {
        imu_fault = 1U;
      }

      HAL_IWDG_Refresh(&hiwdg);
    }
    else
    {
      imu_fault = 1U;
    }
    /* ADC1 -> SRAM surekli DMA transferini baslat (16-bit Half Word buffer) */
      HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma_buf, ADC_DMA_BUF_LEN);

      /* Kritik: Kesme firtinasini (ISR spam) onlemek icin HT ve TC kesmelerini kapat */
      __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
    /* 100 Hz deterministik kontrol dongusunu baslat */
      HAL_TIM_Base_Start_IT(&htim6);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
      while (1)
        {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
          if (tim6_tick_flag != 0U)
          {
            tim6_tick_flag = 0U;
            HAL_IWDG_Refresh(&hiwdg);


            if (imu_fault == 0U)
            {
              if (MPU9250_ReadAll(&imu) == MPU9250_OK)
              {
                imu_err_count = 0U;
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);

                /* 100 Hz sabit ornekleme -> dt = 0.01 s */
                update_complementary_filter(&imu, 0.01f);

                /* TIM3 CCR3 & CCR4 guncelle (Software Clamping: -60..+60 deg) */
                float gain = read_pot_gain();
                uint16_t us_roll  = Servo_SetAngle(&servo_roll,  roll_deg  * gain);
                uint16_t us_pitch = Servo_SetAngle(&servo_pitch, pitch_deg * gain);

                /* Telemetri ve Yesil LED: 100 Hz / 5 = 20 Hz */
                static uint8_t telem_div = 0U;
                telem_div++;
                if (telem_div >= 5U)
                {
                  telem_div = 0U;
                  HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_12);

                  int len = snprintf(usb_tx_buf, sizeof(usb_tx_buf),
                                     "R:%.1f (%uus) | P:%.1f (%uus) | K:%.2f\r\n",
                                     roll_deg, us_roll, pitch_deg, us_pitch, gain);
                  if (len > 0)
                  {
                    CDC_Transmit_FS((uint8_t *)usb_tx_buf, (uint16_t)len);
                  }
                }
              }
              else
              {
                imu_err_count++;
                if (imu_err_count >= 3U)
                {
                  /* Fail-Safe: Servolari guvenli merkeze al, I2C hattini temizle */
                  imu_fault = 1U;
                  Servo_SetNeutral(&servo_roll);
                  Servo_SetNeutral(&servo_pitch);
                  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
                  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
                  MPU9250_I2C3_BusRecovery(&hi2c3);

                  int len = snprintf(usb_tx_buf, sizeof(usb_tx_buf), "FAULT: IMU_TIMEOUT\r\n");
                  if (len > 0)
                  {
                    CDC_Transmit_FS((uint8_t *)usb_tx_buf, (uint16_t)len);
                  }
                }
              }
            }
            else
            {
              /* 100 Hz'de 50 tick = 500 ms aralikla kurtarma dene */
              static uint8_t retry_tick = 0U;
              retry_tick++;
              if (retry_tick >= 50U)
              {
                retry_tick = 0U;
                MPU9250_I2C3_BusRecovery(&hi2c3);

                float saved_gx = imu.gx_bias;
                float saved_gy = imu.gy_bias;
                float saved_gz = imu.gz_bias;

                if (MPU9250_Init(&imu, &hi2c3) == MPU9250_OK)
                {
                  imu.gx_bias = saved_gx;
                  imu.gy_bias = saved_gy;
                  imu.gz_bias = saved_gz;
                  imu_fault = 0U;
                  imu_err_count = 0U;
                }
                else
                {
                  int len = snprintf(usb_tx_buf, sizeof(usb_tx_buf), "FAULT: WAITING_IMU\r\n");
                  if (len > 0)
                  {
                    CDC_Transmit_FS((uint8_t *)usb_tx_buf, (uint16_t)len);
                  }
                }
              }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    tim6_tick_flag = 1U;
  }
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
