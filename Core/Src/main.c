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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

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

uint8_t voice_rx = 0;//接收缓冲变量，串口收到的一个字节先放进这里
volatile uint8_t voice_cmd = 0;
uint8_t bt_rx=0;
volatile uint8_t bt_cmd = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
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

void Key(void)//按键控制灯光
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



static uint8_t BCD_To_Dec(uint8_t value)
{
    return (value >> 4) * 10U + (value & 0x0FU);
}

static uint8_t Dec_To_BCD(uint8_t value)
{
    return ((value / 10U) << 4) | (value % 10U);
}

HAL_StatusTypeDef DS3231_SetTime(uint8_t hour, uint8_t minute, uint8_t second)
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
static uint8_t Knob_Read(uint16_t *value)//读取旋钮 返回两个结果
{
    uint32_t sum = 0;//四次结果 取平均值
    uint8_t i;

    for (i = 0; i < 4; i++)
    {
        if (HAL_ADC_Start(&hadc1) != HAL_OK)//启动ADC
            return 0;//启动失败退出

        if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK)//等待ADC转换
        {
            HAL_ADC_Stop(&hadc1);//超时停止ADC 退出读取
            return 0;
        }

        sum += HAL_ADC_GetValue(&hadc1);//读取ADC转换得到的数字总和
        HAL_ADC_Stop(&hadc1);
    }

    *value = (uint16_t)(sum / 4U);//测量结果
    return 1;//读取成功
}
void TimeAdjustTask(void)
{
    static uint8_t last_time_key = 1;//按键松开
    uint8_t now;
    uint16_t adc;

    now = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);

    if (now != last_time_key)//按键状态变化
    {
        HAL_Delay(20);//消抖
        now = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);

        if (now != last_time_key)
        {
            last_time_key = now;

            if (now == 0)//按键按下
            {
                if (time_set == 0)//正常显示
                {
                    if (rtc_ok==1)//时钟模块读取成功
                    {
                        edit_hour = rtc_hour;
                        edit_minute = rtc_minute;
                        time_save_ok = 0;
                        time_set = 1;//设置小时
                    }
                }
                else if (time_set == 1)
                {
                    time_set = 2;//设置分钟
                }
                else
                {
                    if (DS3231_SetTime(edit_hour, edit_minute,0) == HAL_OK)//转换后数据写入时钟模块
                    {
                        time_save_ok = 1;
                        time_set = 0;

                        rtc_hour = edit_hour;
                        rtc_minute = edit_minute;//同步到正式时间
                        rtc_second = 0;

                        Env_ShowTime(edit_hour,edit_minute,0);//显示
                    }
                    else
                    {
                        time_save_ok = 0;//写入失败 不保存
                    }
                }

                if (time_set != 0)//不处于显示模式
                {
                    Env_ShowEditTime(time_set,edit_hour,edit_minute);//设置时间界面
                }
            }
        }
    }

    if (time_set == 0)//处于正常显示 直接退出
        return;

    if ((uint32_t)(HAL_GetTick() - knob_tick) < 50U)//限制旋钮读取频率
        return;

    knob_tick = HAL_GetTick();

    if (Knob_Read(&adc)==0)//读取旋钮
    {
        knob_ok = 0;//读取失败
        return;
    }

    knob_ok = 1;
    knob_value = adc;

    if (time_set == 1)
    {
        edit_hour = (uint8_t)((uint32_t)adc * 24U / 4096U);//ADC 读数转换成小时
    }
    else
    {
        edit_minute = (uint8_t)((uint32_t)adc * 60U / 4096U);//分钟
    }

    Env_ShowEditTime(time_set,edit_hour,edit_minute);//时间设置界面
}

void VoiceTask(void)
{
    uint8_t cmd;
    uint32_t irq_state;

    irq_state = __get_PRIMASK();//读取当前中断状态
    __disable_irq();//屏蔽普通中断

    cmd = voice_cmd;
    voice_cmd = 0;//清除命令 避免重复执行

    __set_PRIMASK(irq_state);//恢复中断状态

    if (cmd == 0x01)
    {
        on = 1;//开灯

        if (bright == 0)
        {
            bright = 500;
        }

        mode = 1;//使按键状态同步
        Apply();
    }
    else if (cmd == 0x02)
    {
        on = 0;//关灯
        mode = 0;//同步
        Apply();
    }
    else if (cmd == 0x05)//灯颜色声控
   {
    on = 1;
    warm = 0;

    if (bright == 0)
    {
        bright = 500;
    }

    mode = 1;
    Apply();
    }
   else if (cmd == 0x06)
   {
    on = 1;
    warm = 1;

    if (bright == 0)
    {
        bright = 500;
    }

    mode = 1;
    Apply();
   }
   else if (cmd == 0x03)
   {
    if (bright < 200)
    {
        bright = 200;
    }
    else if (bright < 400)
    {
        bright = 400;
    }
    else if (bright < 600)
    {
        bright = 600;
    }
    else if (bright < 800)
    {
        bright = 800;
    }
    else
    {
        bright = 1000;
    }

    on = 1;
    mode = 2;
    step = bright / 200;
    Apply();
   }
    else if (cmd == 0x04)
   {
    if (bright > 800)
    {
        bright = 800;
    }
    else if (bright > 600)
    {
        bright = 600;
    }
    else if (bright > 400)
    {
        bright = 400;
    }
    else
    {
        bright = 200;
    }

    on = 1;
    mode = 2;
    step = bright / 200;
    Apply();
   }

}

void BluetoothTask(void)
{
    uint8_t cmd;
    uint32_t irq_state;


    irq_state=__get_PRIMASK();
    __disable_irq();

    cmd=bt_cmd;
    bt_cmd=0;

    __set_PRIMASK(irq_state);

    if(cmd==0x01)
    {
        on=1;
        if(bright==0)
        {
            bright=500;
        }
        mode=1;
        Apply();
    }
    else if(cmd==0x02)
    {
        on=0;
        mode=0;
        Apply();
    }
    else if(cmd==0x03)
    {
        on=1;
        mode=2;
        if(bright<200)
        {
            bright=200;
        }
        else if(bright<400)
        {
            bright=400;
        }
        else if(bright<600)
        {
            bright=600;
        }
        else if(bright<800)
        {
            bright=800;
        }
        else
           bright=1000;
        step=bright/200;
        Apply();
    }
    else if(cmd==0x04)
    {
        on=1;
        mode=2;
        if(bright>800)
        {
            bright=800;
        }
        else if(bright>600)
        {
            bright=600;
        }
        else if(bright>400)
        {
            bright=400;
        }
        else
            bright=200;
        step=bright/200;
        Apply();
    }
    else if(cmd==0x05)
    {
        on=1;
        warm=0;
        if(bright==0)
        {
            bright=500;
        }
        mode=1;
        Apply();
    }
    else if(cmd==0x06)
    {
        on=1;
        warm=1;
        if(bright==0)
        {
            bright=500;
        }
        mode=1;
        Apply();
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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
on = 1;
mode = 1;
warm = 0;
bright = 500;
Apply();
env_status = Env_Init(&hi2c1);
adc_cal_ok =(HAL_ADCEx_Calibration_Start(&hadc1) == HAL_OK); //ADC校准
{
    uint8_t initial_h, initial_m, initial_s;
    if (DS3231_ReadTime(&initial_h, &initial_m, &initial_s) != HAL_OK &&
        HAL_I2C_GetError(&hi2c2) == HAL_I2C_ERROR_NONE)
    {
        if (DS3231_SetTime(12, 0, 0) == HAL_OK)
            rtc_default_applied = 1;
    }
}
HAL_UART_Receive_IT(&huart1, &voice_rx, 1);
HAL_UART_Receive_IT(&huart2,&bt_rx,1);
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
		ClockTask();
		Env_Task();
		TimeAdjustTask();
        VoiceTask();//声控
        BluetoothTask();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	
    HAL_Delay(1);
		Key();
	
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

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)//判断这次接收是否来自 USART1
    {
        voice_cmd = voice_rx;

        HAL_UART_Receive_IT(&huart1, &voice_rx, 1);//准备接收下一个字节
    }
    else if(huart->Instance==USART2)
    {
        bt_cmd=bt_rx;

        HAL_UART_Receive_IT(&huart2,&bt_rx,1);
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
