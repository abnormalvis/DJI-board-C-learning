/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2022 STMicroelectronics.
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
#include "can.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "CAN_receive.h"
#include "bsp_can.h"
#include "enginer_task.h"
#include "pid.h"
#include "remote_control.h"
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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
fp32 map(fp32 x, fp32 in_min, fp32 in_max, fp32 out_min, fp32 out_max)
{
	return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
} 
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
fp32 M2006_SPEED_pid[3]={M2006_MOTOR_SPEED_PID_KP,M2006_MOTOR_SPEED_PID_KI,M2006_MOTOR_SPEED_PID_KD};    //M2006电机速度环pid
fp32 M2006_POSITION_pid[3]={M2006_MOTOR_POSITION_PID_KP,M2006_MOTOR_POSITION_PID_KI,M2006_MOTOR_POSITION_PID_KD};    //M2006电机位置环pid

fp32 M3508_SPEED_pid[3]={M3508_MOTOR_SPEED_PID_KP,M3508_MOTOR_SPEED_PID_KI,M3508_MOTOR_SPEED_PID_KD};    //M3508电机速度环pid
fp32 M3508_POSITION_pid[3]={M3508_MOTOR_POSITION_PID_KP,M3508_MOTOR_POSITION_PID_KI,M3508_MOTOR_POSITION_PID_KD};    //M3508电机位置环pid

fp32 M6020_SPEED_pid[3]={M6020_MOTOR_SPEED_PID_KP,M6020_MOTOR_SPEED_PID_KI,M6020_MOTOR_SPEED_PID_KD};    //M6020电机速度环pid
fp32 M6020_POSITION_pid[3]={M6020_MOTOR_POSITION_PID_KP,M6020_MOTOR_POSITION_PID_KI,M6020_MOTOR_POSITION_PID_KD};    //M6020电机位置环pid

extern enginer_control_t enginer_move[8];    //电机控制参数结构体变量 
extern motor_measure_t motor_can1_data[8];   //can1接收的电机数据 
extern uint8_t sbus_rx_buf[SBUS_RX_BUF_NUM];   //遥控器接收缓存数据 
extern RC_ctrl_t rc_ctrl;   //遥控器储存结构体变量

fp32 angle1,angle2;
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
  MX_CAN1_Init();
  MX_CAN2_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
	can_filter_init();  //在主函数初始化调用一遍，将CAN屏蔽功能去掉
	HAL_UART_Receive_DMA(&huart3,sbus_rx_buf,18);    //开启串口DMA接收，只需要开一遍就可以轮询接收 
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	
	//初始化0号为3508电机
	enginer_init(&enginer_move[0], M3508_SPEED_pid, M3508_POSITION_pid, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT, \
								M3508_MOTOR_POSITION_PID_MAX_OUT, M3508_MOTOR_POSITION_PID_MAX_IOUT,0);
	
	//初始化1号为2006电机
	enginer_init(&enginer_move[1], M2006_SPEED_pid, M2006_POSITION_pid, M2006_MOTOR_SPEED_PID_MAX_OUT, M2006_MOTOR_SPEED_PID_MAX_IOUT, \
								M2006_MOTOR_POSITION_PID_MAX_OUT, M2006_MOTOR_POSITION_PID_MAX_IOUT,1);
								
	//初始化2号为3508电机
	enginer_init(&enginer_move[2], M3508_SPEED_pid, M3508_POSITION_pid, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT, \
								M3508_MOTOR_POSITION_PID_MAX_OUT, M3508_MOTOR_POSITION_PID_MAX_IOUT,2);
								
	//初始化4号为6020电机
	enginer_init(&enginer_move[4], M6020_SPEED_pid, M6020_POSITION_pid, M6020_MOTOR_SPEED_PID_MAX_OUT, M6020_MOTOR_SPEED_PID_MAX_IOUT, \
								M6020_MOTOR_POSITION_PID_MAX_OUT, M6020_MOTOR_POSITION_PID_MAX_IOUT,4);
	//初始化5号为3508电机
	enginer_init(&enginer_move[5], M3508_SPEED_pid, M3508_POSITION_pid, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT, \
								M3508_MOTOR_POSITION_PID_MAX_OUT, M3508_MOTOR_POSITION_PID_MAX_IOUT,5);
	//初始化6号为3508电机
	enginer_init(&enginer_move[6], M3508_SPEED_pid, M3508_POSITION_pid, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT, \
								M3508_MOTOR_POSITION_PID_MAX_OUT, M3508_MOTOR_POSITION_PID_MAX_IOUT,6);
								
	//给初值
	enginer_move[0].motor.target_angle = 1.0f;
	enginer_move[1].motor.target_speed = 200;
	enginer_move[4].motor.target_angle = 1.0f;
	enginer_move[5].motor.target_angle = 0.0f;
	enginer_move[6].motor.target_angle = 0.0f;
	//点亮板载LED灯,
	HAL_GPIO_WritePin(GPIOH,GPIO_PIN_10,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOH,GPIO_PIN_11,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOH,GPIO_PIN_12,GPIO_PIN_SET);
	
	enginer_move[5].motor.angle = (enginer_move[5].motor.enginer_motor_measure->ecd_count*ECD_RANGE +enginer_move[5].motor.enginer_motor_measure->ecd)*MOTOR_ECD_TO_ANGLE_3508;
	enginer_move[6].motor.angle = (enginer_move[6].motor.enginer_motor_measure->ecd_count*ECD_RANGE +enginer_move[6].motor.enginer_motor_measure->ecd)*MOTOR_ECD_TO_ANGLE_3508;
	
	angle1 = enginer_move[5].motor.angle;
	angle2 = enginer_move[6].motor.angle;
  while (1)
  {
		/*需要调其他电机PID的，将对应的遥控器控制通道改变映射到的电机上，对应的PID参数也可以另外设置PID参数数组赋值，然后结合软件进行调PID*/
		
		
		
		
		//PID控制闭环  （电机控制参数结构体变量，控制模式:0速度1角度，电机角度比） 
		if(rc_ctrl.rc.s[0] == 2){
			for(uint8_t i = 0; i < 8; i++){
				enginer_move[i].motor.give_current = 0;
			}
		}
		else{
//			//将遥控器ch0通道值映射到6020电机的角度控刿 0~360度   		
//			enginer_move[4].motor.target_angle = map(rc_ctrl.rc.ch[0], -660, 660, 0, 6.28);
//			//将遥控器ch1通道值映射到2006电机的速度控制 
//			enginer_move[1].motor.target_speed = map(rc_ctrl.rc.ch[1], -660, 660, -1000, 1000);
//			enginer_move[0].motor.target_speed = map(rc_ctrl.rc.ch[2], -660, 660, -6000, 6000);
//			enginer_move[2].motor.target_speed = enginer_move[0].motor.target_speed;
//			
//			
//			enginer_move[5].motor.target_speed =	map(rc_ctrl.rc.ch[2], -660, 660, -6000, 6000);
//			enginer_move[6].motor.target_speed = map(rc_ctrl.rc.ch[2], -660, 660, -6000, 6000);
//			
//			
//			PIDrealize(&enginer_move[0],0,MOTOR_ECD_TO_ANGLE_3508);
//			PIDrealize(&enginer_move[1],0,MOTOR_ECD_TO_ANGLE_2006);
//			PIDrealize(&enginer_move[2],0,MOTOR_ECD_TO_ANGLE_3508);
//			PIDrealize(&enginer_move[4],0,MOTOR_ECD_TO_ANGLE_6020);
//			PIDrealize(&enginer_move[5],0,MOTOR_ECD_TO_ANGLE_3508);
//			PIDrealize(&enginer_move[6],0,MOTOR_ECD_TO_ANGLE_3508);
				if(rc_ctrl.rc.s[1] == 1){
					enginer_move[0].motor.give_current = -16000;
					enginer_move[1].motor.give_current = 16000;
				}
				else{
					enginer_move[0].motor.target_speed = 0;
					enginer_move[1].motor.target_speed = 0;
					PIDrealize(&enginer_move[0],0,MOTOR_ECD_TO_ANGLE_3508);
					PIDrealize(&enginer_move[1],0,MOTOR_ECD_TO_ANGLE_3508);
				}
		}
		
		
		
		//将解算好的电流发送出去给电机
		CAN1_cmd_0_3(enginer_move[0].motor.give_current,enginer_move[1].motor.give_current,enginer_move[2].motor.give_current,enginer_move[3].motor.give_current);
		CAN1_cmd_4_7(enginer_move[4].motor.give_current,enginer_move[5].motor.give_current,enginer_move[6].motor.give_current,enginer_move[7].motor.give_current);
		HAL_Delay(10);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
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
