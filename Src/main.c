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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "lamp_env.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DS3231_ADDR (0x68U << 1)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
volatile HAL_StatusTypeDef env_status = HAL_ERROR;
volatile uint8_t rtc_hour = 0;
volatile uint8_t rtc_minute = 0;
volatile uint8_t rtc_second = 0;
volatile uint8_t rtc_ok = 0;
volatile uint8_t rtc_raw[3] = {0};
volatile uint8_t rtc_default_applied = 0;
volatile uint32_t rtc_read_count = 0, rtc_error = 0;
volatile uint32_t rtc_scl_high = 0, rtc_sda_high = 0;

static uint32_t rtc_tick = 0;

uint8_t time_set = 0;


uint8_t edit_hour = 0;
uint8_t edit_minute = 0;


volatile uint16_t knob_value = 0;
volatile uint8_t knob_ok = 0;
volatile uint8_t time_save_ok = 0;
volatile uint8_t adc_cal_ok = 0;

static uint32_t knob_tick = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint16_t bright = 500;   
uint8_t on = 0, warm = 0; 

void Apply(void) {
    if (!on) {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
    } else if (warm) {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, bright);
    } else {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, bright);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
    }
}


uint8_t mode = 0, last = 1, step = 0;
uint32_t tick = 0;

void Key(void)
{
    uint8_t now = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4);

    if (now != last && HAL_GetTick() - tick > 50)
    {
        tick = HAL_GetTick();
        last = now;

        if (now == 0)  
        {
            if (mode == 0)
            {
                on = !on;       
                if (on)
                    mode = 1;
            }
            else if (mode == 1)
            {
                on = 1;
                warm = !warm;   
                bright = 200;   
                step = 1;
                mode = 2;
            }
            else
            {
                if (step < 5)
                {
                    step++;
                    bright = step * 200;
                }
                else
                {
                    on = 0;     
                    mode = 0;
                }
            }

            Apply();
        }
    }
}



/* BCD ?????????,?? 0x25 ? 25 */
static uint8_t BCD_To_Dec(uint8_t value)
{
    return (value >> 4) * 10U + (value & 0x0FU);
}

/* ??????? BCD,?? 25 ? 0x25 */
static uint8_t Dec_To_BCD(uint8_t value)
{
    return ((value / 10U) << 4) | (value % 10U);
}

/* ?????,?? 24 ??? */
HAL_StatusTypeDef DS3231_SetTime(uint8_t hour,
                               uint8_t minute,
                               uint8_t second)
{
    uint8_t data[3];

    if (hour > 23U || minute > 59U || second > 59U)
        return HAL_ERROR;

    data[0] = Dec_To_BCD(second);
    data[1] = Dec_To_BCD(minute);
    data[2] = Dec_To_BCD(hour);

    return HAL_I2C_Mem_Write(&hi2c2,
                            DS3231_ADDR,
                            0x00,
                            I2C_MEMADD_SIZE_8BIT,
                            data,
                            3,
                            100);
}

static HAL_StatusTypeDef DS3231_ReadTime(uint8_t *hour,
                                        uint8_t *minute,
                                        uint8_t *second)
{
    uint8_t data[3];
    uint8_t h, m, s;

    if (HAL_I2C_Mem_Read(&hi2c2,
                        DS3231_ADDR,
                        0x00,
                        I2C_MEMADD_SIZE_8BIT,
                        data,
                        3,
                        100) != HAL_OK)
    {
        return HAL_ERROR;
    }

    rtc_raw[0] = data[0];
    rtc_raw[1] = data[1];
    rtc_raw[2] = data[2];
    s = BCD_To_Dec(data[0] & 0x7FU);
    m = BCD_To_Dec(data[1] & 0x7FU);

    if (data[2] & 0x40U)
    {
        
        h = BCD_To_Dec(data[2] & 0x1FU);
        if (h < 1U || h > 12U)
            return HAL_ERROR;

        h %= 12U;
        if (data[2] & 0x20U)
            h += 12U;
    }
    else
    {
        h = BCD_To_Dec(data[2] & 0x3FU);
    }

    if (h > 23U || m > 59U || s > 59U)
        return HAL_ERROR;

    *hour = h;
    *minute = m;
    *second = s;
    return HAL_OK;
}


void ClockTask(void)
{
    uint8_t h, m, s;

    if ((uint32_t)(HAL_GetTick() - rtc_tick) < 200U)
        return;

    rtc_tick = HAL_GetTick();

    rtc_read_count++;
    rtc_scl_high = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10);
    rtc_sda_high = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11);
    if (DS3231_ReadTime(&h, &m, &s) == HAL_OK)
    {
        rtc_hour = h;
        rtc_minute = m;
        rtc_second = s;
        rtc_ok = 1;
        rtc_error = 0;
			if(time_set==0)
			{
			  Env_ShowTime(h, m, s);
			}
    }
    else
    {
        rtc_ok = 0;
        rtc_error = HAL_I2C_GetError(&hi2c2);
    }
}
static uint8_t Knob_Read(uint16_t *value)
{
    uint32_t sum = 0;
    uint8_t i;

    for (i = 0; i < 4; i++)
    {
        if (HAL_ADC_Start(&hadc1) != HAL_OK)
            return 0;

        if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK)
        {
            HAL_ADC_Stop(&hadc1);
            return 0;
        }

        sum += HAL_ADC_GetValue(&hadc1);
        HAL_ADC_Stop(&hadc1);
    }

    *value = (uint16_t)(sum / 4U);
    return 1;
}
void TimeAdjustTask(void)
{
    static uint8_t last_time_key = 1;
    uint8_t now;
    uint16_t adc;

    now = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);

    if (now != last_time_key)
    {
        HAL_Delay(20);
        now = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);

        if (now != last_time_key)
        {
            last_time_key = now;

            if (now == 0)
            {
                if (time_set == 0)
                {
                    if (rtc_ok)
                    {
                        edit_hour = rtc_hour;
                        edit_minute = rtc_minute;
                        time_save_ok = 0;
                        time_set = 1;
                    }
                }
                else if (time_set == 1)
                {
                    time_set = 2;
                }
                else
                {
                    if (DS3231_SetTime(edit_hour,
                                       edit_minute,
                                       0) == HAL_OK)
                    {
                        time_save_ok = 1;
                        time_set = 0;

                        rtc_hour = edit_hour;
                        rtc_minute = edit_minute;
                        rtc_second = 0;

                        Env_ShowTime(edit_hour,
                                     edit_minute,
                                     0);
                    }
                    else
                    {
                        time_save_ok = 0;
                    }
                }

                if (time_set != 0)
                {
                    Env_ShowEditTime(time_set,
                                     edit_hour,
                                     edit_minute);
                }
            }
        }
    }

    if (time_set == 0)
        return;

    if ((uint32_t)(HAL_GetTick() - knob_tick) < 50U)
        return;

    knob_tick = HAL_GetTick();

    if (!Knob_Read(&adc))
    {
        knob_ok = 0;
        return;
    }

    knob_ok = 1;
    knob_value = adc;

    if (time_set == 1)
    {
        edit_hour = (uint8_t)((uint32_t)adc * 24U / 4096U);
    }
    else
    {
        edit_minute = (uint8_t)((uint32_t)adc * 60U / 4096U);
    }

    Env_ShowEditTime(time_set,
                     edit_hour,
                     edit_minute);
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
  MX_TIM2_Init();
  MX_I2C1_Init();
  MX_ADC1_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
on = 1;
mode = 1;
warm = 0;
bright = 500;
Apply();
env_status = Env_Init(&hi2c1);
adc_cal_ok =(HAL_ADCEx_Calibration_Start(&hadc1) == HAL_OK);
/* Recover invalid clock contents only; leave valid time unchanged. */
{
    uint8_t initial_h, initial_m, initial_s;
    if (DS3231_ReadTime(&initial_h, &initial_m, &initial_s) != HAL_OK &&
        HAL_I2C_GetError(&hi2c2) == HAL_I2C_ERROR_NONE)
    {
        if (DS3231_SetTime(12, 0, 0) == HAL_OK)
            rtc_default_applied = 1;
    }
}
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
		ClockTask();
		Env_Task();
		TimeAdjustTask();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	
    HAL_Delay(1);
		Key();
	
    }

	
	}
		
 
  /* USER CODE END 3 */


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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA4 PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
