/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "nrf24l01p.h"
#include "mpu6050.h"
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
int __io_putchar(int ch)
{
  if (ch == '\n') {
    __io_putchar('\r');
  }

  HAL_UART_Transmit(&huart2, (uint8_t*)&ch, 1, HAL_MAX_DELAY);

  return 1;
}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
volatile uint8_t data_ready = 0;
int8_t rx_data[NRF24L01P_PAYLOAD_LENGTH] = {};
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
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_SPI2_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  /* --- INICJALIZACJA CZUJNIKÓW --- */
  while (MPU6050_Init(&hi2c1) == 1);
  nrf24l01p_rx_init(2500, _1Mbps);

  /* --- STRUKTURA DANYCH MPU6050 --- */
  MPU6050_t MPU6050;

  /* --- DANE Z ODBIORNIKA --- */
  uint16_t throtle = 0;
  int8_t x_zadany = 0;
  int8_t y_zadany = 0;
  int8_t z_zadany = 0;

  /* --- SYGNAŁY PWM NA SILNIKI --- */
  uint16_t backL  = 0;
  uint16_t backR  = 0;
  uint16_t frontR = 0;
  uint16_t frontL = 0;

  /* --- KALIBRACJA ŻYROSKOPU --- */
  double Z_blad       = 0.0;
  double KalmanX_blad = 0.0;
  double KalmanY_blad = 0.0;

  /* --- BŁĘDY PID --- */
  double ErrorX = 0.0;
  double ErrorY = 0.0;
  double ErrorZ = 0.0;

  /* --- PARAMETRY PID --- */
  double Px = 0.6, Ix = 3.5, Dx = 0.03;
  double Py = 0.6, Iy = 3.5, Dy = 0.03;
  double Pz = 2.0, Iz = 12.0, Dz = 0.0;

  /* --- POPRZEDNIE BŁĘDY --- */
  double PrevErrorX = 0.0;
  double PrevErrorY = 0.0;
  double PrevErrorZ = 0.0;

  /* --- INTEGRATORY --- */
  double PrevIX = 0.0;
  double PrevIY = 0.0;
  double PrevIZ = 0.0;

  /* --- SKŁADOWE PID --- */
  double PXwynik, IXwynik, DXwynik;
  double PYwynik, IYwynik, DYwynik;
  double PZwynik, IZwynik, DZwynik;

  /* --- WYJŚCIA PID --- */
  int16_t PID_x = 0;
  int16_t PID_y = 0;
  int16_t PID_z = 0;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  /* --- KALIBRACJA IMU (MPU6050) --- */
  Z_blad = 0.0;
  KalmanX_blad = 0.0;
  KalmanY_blad = 0.0;

  for (uint16_t i = 0; i < 2000; i++)
  {
      MPU6050_Read_All(&hi2c1, &MPU6050);

      Z_blad       += MPU6050.Gz;
      KalmanX_blad += MPU6050.KalmanAngleX;
      KalmanY_blad += MPU6050.KalmanAngleY;

      HAL_Delay(1);
  }

  Z_blad       /= 2000.0;
  KalmanX_blad /= 2000.0;
  KalmanY_blad /= 2000.0;


  /* --- KALIBRACJA ESC --- */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

  /* Maksymalny sygnał – wejście w tryb kalibracji */
  TIM1->CCR1 = 2000;
  TIM1->CCR2 = 2000;
  TIM1->CCR3 = 2000;
  TIM1->CCR4 = 2000;

  HAL_Delay(4000);

  /* Minimalny sygnał – zapisanie zakresu */
  TIM1->CCR1 = 1015;
  TIM1->CCR2 = 1015;
  TIM1->CCR3 = 1015;
  TIM1->CCR4 = 1015;

  HAL_Delay(4000);


  while (1)
  {
	  /* --- ODBIÓR DANYCH Z RADIA --- */
	  if (data_ready)
	  {
	      data_ready = 0;

	      throtle   = (uint8_t)rx_data[0] << 8 | (uint8_t)rx_data[1];
	      x_zadany  = rx_data[2];
	      y_zadany  = rx_data[3];
	      z_zadany  = rx_data[4];
	  }

	  /* --- ODCZYT IMU --- */
	  MPU6050_Read_All(&hi2c1, &MPU6050);

	  /* --- OBLICZENIE BŁĘDÓW --- */
	  ErrorX = x_zadany - (MPU6050.KalmanAngleX - KalmanX_blad);
	  ErrorY = y_zadany - (MPU6050.KalmanAngleY - KalmanY_blad);
	  ErrorZ = z_zadany - (MPU6050.Gz - Z_blad);

	  double dt = 0.002;

	  /* --- PID X --- */
	  PXwynik = Px * ErrorX;
	  IXwynik = PrevIX + Ix * (ErrorX + PrevErrorX) * dt / 2;
	  DXwynik = Dx * (ErrorX - PrevErrorX) / dt;
	  PID_x   = PXwynik + IXwynik + DXwynik;

	  /* --- PID Y (POPRAWIONY BŁĄD!) --- */
	  PYwynik = Py * ErrorY;
	  IYwynik = PrevIY + Iy * (ErrorY + PrevErrorY) * dt / 2;   // ← tu był błąd!
	  DYwynik = Dy * (ErrorY - PrevErrorY) / dt;
	  PID_y   = PYwynik + IYwynik + DYwynik;

	  /* --- PID Z --- */
	  PZwynik = Pz * ErrorZ;
	  IZwynik = PrevIZ + Iz * (ErrorZ + PrevErrorZ) * dt / 2;
	  DZwynik = Dz * (ErrorZ - PrevErrorZ) / dt;
	  PID_z   = PZwynik + IZwynik + DZwynik;

	  /* --- ZAPAMIĘTANIE POPRZEDNICH WARTOŚCI --- */
	  PrevErrorX = ErrorX;
	  PrevErrorY = ErrorY;
	  PrevErrorZ = ErrorZ;

	  PrevIX = IXwynik;
	  PrevIY = IYwynik;
	  PrevIZ = IZwynik;

	  /* --- MIKSER SILNIKÓW --- */
	  backL  = throtle + PID_x + PID_y + PID_z;
	  backR  = throtle - PID_x + PID_y - PID_z;
	  frontR = throtle - PID_x - PID_y - PID_z;
	  frontL = throtle + PID_x - PID_y + PID_z;

	  /* --- OGRANICZENIA PWM --- */
	  if (backL  < 1000) backL  = 1000;
	  if (backR  < 1000) backR  = 1000;
	  if (frontL < 1000) frontL = 1000;
	  if (frontR < 1000) frontR = 1000;

	  if (backL  > 2000) backL  = 2000;
	  if (backR  > 2000) backR  = 2000;
	  if (frontL > 2000) frontL = 2000;
	  if (frontR > 2000) frontR = 2000;

	  /* --- WYJŚCIE NA SILNIKI --- */
	  TIM1->CCR1 = backL;
	  TIM1->CCR2 = backR;
	  TIM1->CCR3 = frontR;
	  TIM1->CCR4 = frontL;

	  /* --- CZAS PĘTLI --- */
	  HAL_Delay(2);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL10;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_I2C1|RCC_PERIPHCLK_TIM1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.Tim1ClockSelection = RCC_TIM1CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == NRF24L01P_IRQ_PIN_NUMBER)
    {
        // Odbierz dane w przerwaniu
        nrf24l01p_rx_receive(rx_data);

        // Ustaw flagę, że dane są gotowe do przetworzenia
        data_ready = 1;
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

#ifdef  USE_FULL_ASSERT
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
