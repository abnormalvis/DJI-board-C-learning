/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : STM32F407 PID电机控制系统主程序
 * @details        : 基于STM32F407VET6的电机PID闭环控制系统
 *                   主要功能:
 *                   - CAN总线电机通信
 *                   - 双环PID控制算法 (角度环+速度环)  
 *                   - 遥控器SBUS通信
 *                   - 电机角度精确控制
 * @date           : 2024-09-15
 * @version        : v1.0
 ******************************************************************************
 * @attention
 *
 * <h2><center>&copy; Copyright (c) 2020 STMicroelectronics.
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

/* 系统头文件包含 ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"      ///< CAN总线配置
#include "dma.h"      ///< DMA配置  
#include "tim.h"      ///< 定时器配置
#include "usart.h"    ///< 串口配置
#include "gpio.h"     ///< GPIO配置

/* 用户头文件包含 ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_can.h"      ///< CAN总线板级支持包
#include "CAN_receive.h"  ///< CAN接收和PID控制模块

/* 外部变量声明 */
extern int a;                     ///< 目标角度变量
extern uint8_t system_init_flag;  ///< 系统初始化标志
extern uint32_t system_time_ms;   ///< 系统时间计数器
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
RC_Ctl_t RC_Ctl;            // 声明遥控器数据结构体
uint8_t sbus_rx_buffer[18]; // 声明遥控器缓存数组

int set_current = 0;

extern int a;                                // 电机目标角度 基于零位（从CAN_receive.c访问）
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
 * @brief  应用程序入口点
 * @retval int 程序退出状态码 (正常情况下不会返回)
 * @note   初始化所有外设，启动PID控制系统
 */
int main(void)
{
  /* USER CODE BEGIN 1 */
  /* 用户初始化代码区域1 - 在系统初始化前执行 */
  /* USER CODE END 1 */

  /* MCU配置 --------------------------------------------------------*/

  /* 复位所有外设，初始化Flash接口和系统滴答定时器 */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* 用户初始化代码区域2 - 在HAL初始化后执行 */
  /* USER CODE END Init */

  /* 配置系统时钟 */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* 用户系统初始化代码区域 - 在时钟配置后执行 */
  /* USER CODE END SysInit */

  /* 初始化所有配置的外设 */
  MX_GPIO_Init();        ///< 初始化GPIO
  MX_DMA_Init();         ///< 初始化DMA
  MX_TIM8_Init();        ///< 初始化定时器8
  MX_TIM1_Init();        ///< 初始化定时器1
  MX_USART3_UART_Init(); ///< 初始化串口3 (遥控器接收)
  MX_CAN1_Init();        ///< 初始化CAN1总线
  MX_CAN2_Init();        ///< 初始化CAN2总线
  
  /* USER CODE BEGIN 2 */
  /* 用户外设初始化代码区域 - 在所有外设初始化后执行 */
  can_filter_init();     ///< 配置CAN接收过滤器
  HAL_UART_Receive_DMA(&huart3, sbus_rx_buffer, 18);  ///< 启动SBUS遥控器数据DMA接收
  
  /* 延时等待系统稳定 */
  HAL_Delay(2000);  ///< 等待2秒，确保所有硬件初始化完成
  
  /* 初始化电机PID控制器 */
  PID_motor_init();  ///< 配置所有电机的PID参数
  
  /* 系统初始化完成标志 */
  system_init_flag = 1;
  /* USER CODE END 2 */

  /* 主循环 - 系统核心控制逻辑 */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 系统时间计数器（简单的毫秒计数） */
    system_time_ms++;
    HAL_Delay(1);  ///< 1毫秒延时，控制循环频率

    /* 检查系统是否完成初始化 */
    if (system_init_flag == 0)
    {
      continue;  ///< 如果系统未完成初始化，跳过控制逻辑
    }

    /*=================================================================
                            电机测试控制逻辑
    =================================================================*/
    
    /* 分阶段测试电机运行 */
    if (system_time_ms < 5000)
    {
      /* 0-5秒: 保持原位不动 */
      a = 0;
    }
    else if (system_time_ms < 10000)
    {
      /* 5-10秒: 转90度测试 */
      a = 90;
    }
    else if (system_time_ms < 15000)
    {
      /* 10-15秒: 转180度测试 */
      a = 180;
    }
    else if (system_time_ms < 20000)
    {
      /* 15-20秒: 转360度测试(一整圈) */
      a = 360;
    }
    else if (system_time_ms < 25000)
    {
      /* 20-25秒: 回到原位 */
      a = 0;
    }
    else
    {
      /* 25秒后: 循环测试 - 重置时间计数器 */
      system_time_ms = 0;
    }

    /* 执行PID闭环控制算法 */
    PIDrealize();  ///< 根据目标角度a计算出目标电流值

    /* 调试信息获取（可在调试时设置断点观察） */
    if (system_time_ms % 1000 == 0)  ///< 每秒调用一次
    {
        get_motor_debug_info(1);  ///< 获取电机1的调试信息
    }

    /* 向底盘电机发送控制指令 */
    /* 
     * 控制逻辑说明:
     * 1. PIDrealize()函数根据目标角度(a)和当前角度，通过双环PID计算出目标电流
     * 2. 目标电流存储在boss3508_motor_target[1].targetcurrent中  
     * 3. 通过CAN总线将电流指令发送给电机驱动器
     * 4. 电机根据电流大小产生相应的转矩，实现精确的角度控制
     * 
     * 测试说明:
     * - 只控制电机1进行测试，其他电机电流设为0
     * - 可以根据需要修改为控制所有电机
     */
    CAN_cmd_chassis(boss3508_motor_target[1].targetcurrent,  ///< 电机1目标电流(测试电机)
                    0,                                       ///< 电机2目标电流(关闭)
                    0,                                       ///< 电机3目标电流(关闭)
                    0);                                      ///< 电机4目标电流(关闭)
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

  /** Configure the main internal regulator output voltage
   */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  /** Initializes the CPU, AHB and APB busses clocks
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB busses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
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
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *UartHandle)
{
  RC_Ctl.rc.ch0 = (sbus_rx_buffer[0] | (sbus_rx_buffer[1] << 8)) & 0x07ff;
  RC_Ctl.rc.ch1 = ((sbus_rx_buffer[1] >> 3) | (sbus_rx_buffer[2] << 5)) & 0x07ff;
  RC_Ctl.rc.ch2 = ((sbus_rx_buffer[2] >> 6) | (sbus_rx_buffer[3] << 2) | (sbus_rx_buffer[4] << 10)) & 0x07ff;
  RC_Ctl.rc.ch3 = ((sbus_rx_buffer[4] >> 1) | (sbus_rx_buffer[5] << 7)) & 0x07ff;
  RC_Ctl.rc.s1 = ((sbus_rx_buffer[5] >> 4) & 0x000C) >> 2;
  RC_Ctl.rc.s2 = ((sbus_rx_buffer[5] >> 4) & 0x0003);

  RC_Ctl.mouse.x = sbus_rx_buffer[6] | (sbus_rx_buffer[7] << 8);   //!< Mouse X axis
  RC_Ctl.mouse.y = sbus_rx_buffer[8] | (sbus_rx_buffer[9] << 8);   //!< Mouse Y axis
  RC_Ctl.mouse.z = sbus_rx_buffer[10] | (sbus_rx_buffer[11] << 8); //!< Mouse Z axis
  RC_Ctl.mouse.press_l = sbus_rx_buffer[12];                       //!< Mouse Left Is Press
  RC_Ctl.mouse.press_r = sbus_rx_buffer[13];                       //!< Mouse Right Is Press
  RC_Ctl.key.v = sbus_rx_buffer[14] | (sbus_rx_buffer[15] << 8);   //!< KeyBoard value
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
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
