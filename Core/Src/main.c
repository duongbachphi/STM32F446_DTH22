/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stm32f4xx_hal.h"
#include "rs232_application.h"
#include <stdbool.h>
#include "lcd.h"
#include "dth22.h"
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
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */
extern uint8_t pbtempbuff[MAIN_BUF_SIZE];

uint8_t uart3_Rx_data[5];
uint8_t Rx_data_t[5];
uint8_t uart3_data[1];
uint8_t uart3_rx_data_cnt;
uint8_t uart3_rx_data_no_of_byte;
uint8_t Tx_len;
uint8_t uart2_Tx_data[49];
uint8_t Flag_UART3_Signal;
uint8_t uart3_rx_start_receive_flag;
uint32_t uart3_rx_tickstart = 0U;

uint8_t uart2_Rx_data[6];
uint8_t uart2_Rx_data_t[6];
uint8_t uart2_data[1];
uint8_t uart2_rx_data_cnt;
uint8_t uart2_rx_data_no_of_byte;
uint8_t Flag_UART2_Signal;
uint32_t uart2_rx_tickstart = 0U;

uint8_t checksum = 0x01;

uint8_t aTxStartMessage[] = {0x0a,0x0d,0x2a,0x2a,0x2a,0x2a,0x45,0x6e,0x32,0x63,0x6f,
		0x72,0x65,0x20,0x64,0x65,0x62,0x75,0x67,0x2a,0x2a,0x2a,0x2a,0x0d,0x0a,
		0x2a,0x2a,0x2a,0x2a,0x76,0x65,0x72,0x3a,0x30,0x33,0x30,0x33,
		0x2a,0x2a,0x2a,0x2a,0x0d,0x0a};

//MA filter variable
FilterTypeDef DelPwrFilterStruct;
FilterTypeDef SetPwrFilterStruct;
FilterTypeDef DcVoltFilterStruct;
FilterTypeDef DcCurrFilterStruct;
FilterTypeDef FreqFilterStruct;
FilterTypeDef IcmLevelFilterStruct;
FilterTypeDef RfPhaseFilterStruct;
int DelPwrFilterWindow   = 5;
int SetPwrFilterWindow   = 5;
int DcVoltFilterWindow   = 5;
int DcCurrFilterWindow   = 5;
int FreqFilterWindow     = 5;
int IcmLevelFilterWindow = 5;
int RfPhaseFilterWindow  = 5;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
static void Data_Buffer_Init (void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	uint8_t i;
	if(huart->Instance == USART3)
	{
		Rx_data_t[uart3_rx_data_cnt] = uart3_data[0];
		if (uart3_rx_data_cnt == 0)
	    {
			uart3_rx_tickstart = HAL_GetTick();
			uart3_rx_start_receive_flag = 1;
	    }
		uart3_rx_data_cnt++;
		if (uart3_rx_data_cnt == uart3_rx_data_no_of_byte)
		{
			for (i = 0; i< uart3_rx_data_no_of_byte; i++)
			{
				uart3_Rx_data[i] = Rx_data_t[i];
			}
			uart3_rx_data_cnt = 0;
			Flag_UART3_Signal = TRUE;
			uart3_rx_start_receive_flag = 0;
		}
		HAL_UART_Receive_IT(&huart3, uart3_data, 1);
	}
	if(huart->Instance == USART2)
	{
		uart2_Rx_data_t[uart2_rx_data_cnt] = uart2_data[0];
		uart2_rx_data_cnt++;
		if (uart2_rx_data_cnt == uart2_rx_data_no_of_byte)
		{
			for (i = 0; i< uart2_rx_data_no_of_byte; i++)
			{
				uart2_Rx_data[i] = uart2_Rx_data_t[i];
			}
			uart2_rx_data_cnt = 0;
			Flag_UART2_Signal = TRUE;
		}
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
	}
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
	//1. Increase the main buffer size
	//2. Add command to read the version
	//3. Change MCU-FPGA protocol for FPGA Release 2.5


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
  MX_USART3_UART_Init();
  MX_USART2_UART_Init();
  MX_USART6_UART_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); // LD2 OFF
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET); // LD1 OFF
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET); // LD3 OFF

  //Init timer
  HAL_TIM_Base_Start(&htim3);

  //Init data buffer
  Data_Buffer_Init();
  //Version
  pbtempbuff[0x7b]=0x00;
  pbtempbuff[0x7c]=0x00;
  pbtempbuff[0x7d]=0x03;
  pbtempbuff[0x7e]=0x03;  //Change this number when release
  pbtempbuff[0x7f]=0x00;  //Customer mode=0x00 or Engineer mode=0x0f

  HAL_Delay(2000);
  HAL_UART_Transmit(&huart3, aTxStartMessage, sizeof(aTxStartMessage), 100);
  HAL_Delay(1000);

  //Initialize LCD
  InitializeLCD();
  PrintStartMessage();

  //Init moving average filter
  Moving_Average_Init(&DelPwrFilterStruct,DelPwrFilterWindow);
  Moving_Average_Init(&SetPwrFilterStruct,SetPwrFilterWindow);
  Moving_Average_Init(&DcVoltFilterStruct,DcVoltFilterWindow);
  Moving_Average_Init(&DcCurrFilterStruct,DcCurrFilterWindow);
  Moving_Average_Init(&FreqFilterStruct,FreqFilterWindow);
  Moving_Average_Init(&IcmLevelFilterStruct,IcmLevelFilterWindow);
  Moving_Average_Init(&RfPhaseFilterStruct,RfPhaseFilterWindow);


  Flag_UART3_Signal = FALSE;
  uart3_rx_data_cnt = 0; uart3_rx_data_no_of_byte = 5;
  HAL_UART_Receive_IT(&huart3, uart3_data, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  Update_param();
	  HAL_Delay(20);

	  if (Flag_UART3_Signal == TRUE)
	  {
		  if (uart3_Rx_data[0] != 0x00)
		  {
			  App_processCMD(uart3_Rx_data, uart3_rx_data_no_of_byte, uart2_Tx_data, &Tx_len);
			  // check error
			  HAL_UART_Transmit(&huart3, uart2_Tx_data, (uint16_t)Tx_len, 1000);
			  uart3_Rx_data[0] = 0x00;
		  }
		  Flag_UART3_Signal = FALSE;
		  __HAL_UART_FLUSH_DRREGISTER(&huart3);
	  }
	  else
	  {
		   //Timeout occured
		  if ((uart3_rx_start_receive_flag == 1)&&((uint32_t)(HAL_GetTick() - uart3_rx_tickstart) >= UART3_RX_TIMEOUT))
		  {
			  __HAL_UART_FLUSH_DRREGISTER(&huart3);
			  uart3_rx_data_cnt = 0;
			  uart3_rx_start_receive_flag = 0;
			  HAL_UART_Receive_IT(&huart3, uart3_data, 1);
			  Flag_UART3_Signal = FALSE;
		  }
	  }
	  UpdateLCD();
	  Update_DTH22();
	  //HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);  // LD3 ON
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
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 160;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  RCC_OscInitStruct.PLL.PLLR = 2;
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

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 80-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 9600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PG2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

}

/* USER CODE BEGIN 4 */
static void Data_Buffer_Init (void)
{
	uint8_t i;
	for (i = 0; i < MAIN_BUF_SIZE;i++)
	{
		pbtempbuff[i] = 0xFF;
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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
