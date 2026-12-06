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
#include "math.h"
#include <string.h>
#include "as5600.h"
#include <stdio.h>
#include "mpu6500.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ZERO_OFFSET 239
#define POLE_PAIRS   7
#define max_Uq   0.3f
#define min_Uq   (-0.3f)
#define max_integ 2
#define min_integ (-2)
#define max_aim_speed 20
#define min_aim_speed (-20)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
float step = 0.002f;
volatile float theta = 0;
volatile float as5600_rad;
volatile float speed;
volatile float LPF = 0;
volatile float Uq = 0;
volatile float aim_speed;
volatile float aim_angle = 0;
volatile float mech_angle;
volatile float angle_x, angle_y, angle_z = 0;
volatile float center_angle;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM3_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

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
	MX_USART1_UART_Init();
	MX_TIM3_Init();
	MX_I2C1_Init();
	MX_TIM2_Init();
	MX_I2C2_Init();
	/* USER CODE BEGIN 2 */
	char buf[200];
	uint16_t raw_center_angle;
	as5600_BusRecover();
	HAL_StatusTypeDef st_asstart =AS5600_Read(&raw_center_angle);
	if(st_asstart == HAL_OK){
		center_angle = raw_center_angle /4096.0f *6.2832f;
		sprintf(buf, "init_mechdata get successfully\r\n");
		HAL_UART_Transmit(&huart1, (uint8_t*) buf, strlen(buf), 100);
	}
	else{
		sprintf(buf, "init_mechdata get failed\r\n");
		HAL_UART_Transmit(&huart1, (uint8_t*) buf, strlen(buf), 100);
		while(1){
			HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
			HAL_Delay(500);
		}
	}
	int count_angle = 0;
	float sum_acc_x = 0, sum_acc_y = 0;
	MPU_Data begin_data;

	HAL_StatusTypeDef st_mpu = MPU_Init(); //含总线恢复
	//初始角度计算
	if (st_mpu == HAL_OK) {
		sprintf(buf, "mpu wake success\r\n");
		HAL_UART_Transmit(&huart1, (uint8_t*) buf, strlen(buf), 100);
	} else {
		sprintf(buf, "mpu wake fail\r\n");
		HAL_UART_Transmit(&huart1, (uint8_t*) buf, strlen(buf), 100);
	}
	for (int i = 0; i < 100; i++) {
		HAL_StatusTypeDef st_begin_angle = MPU_Read(&begin_data);
		if (st_begin_angle == HAL_OK) {
			sum_acc_x += atan2f(-begin_data.ay_g, -begin_data.az_g) * 57.2958f;
			sum_acc_y += atan2f(begin_data.ax_g,
					sqrtf(
							begin_data.ay_g * begin_data.ay_g
									+ begin_data.az_g * begin_data.az_g))
					* 57.2958f;
			count_angle++;
		}
		HAL_Delay(2);
	}
	if (count_angle == 0) {
		sprintf(buf, "init angle fail\r\n");
		HAL_UART_Transmit(&huart1, (uint8_t*) buf, strlen(buf), 100);
	  	while(1){
	  		HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
	  		HAL_Delay(200);
	  	}
	}
	else{
		angle_x = sum_acc_x / count_angle;
		angle_y = sum_acc_y / count_angle;
	}


	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 2500);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 2500);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 2500);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
	HAL_TIM_Base_Start_IT(&htim2);

	uint32_t last_print = 0;

	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1) {
		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */
		uint32_t now = HAL_GetTick();
		if (now - last_print > 100) {
			float as5600_deg = as5600_rad * 360.0f / 6.2832f;
			sprintf(buf,
					"angle=%.2f,aim=%.2f,aim_speed=%.2f,speed=%.2f,Uq=%.3f,angle_x=%.2f,angle_y=%.2f\r\n",
					mech_angle / 6.2832f * 360, aim_angle / 6.2832f * 360,
					aim_speed, LPF, Uq, angle_x, angle_y);
			HAL_UART_Transmit(&huart1, (uint8_t*) buf, strlen(buf), 100);
			last_print = now;
		}
	}
	/* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
	RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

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
	RCC_OscInitStruct.PLL.PLLM = 12;
	RCC_OscInitStruct.PLL.PLLN = 96;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
	RCC_OscInitStruct.PLL.PLLQ = 4;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) {
		Error_Handler();
	}
}

/**
 * @brief I2C1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C1_Init(void) {

	/* USER CODE BEGIN I2C1_Init 0 */

	/* USER CODE END I2C1_Init 0 */

	/* USER CODE BEGIN I2C1_Init 1 */

	/* USER CODE END I2C1_Init 1 */
	hi2c1.Instance = I2C1;
	hi2c1.Init.ClockSpeed = 400000;
	hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
	hi2c1.Init.OwnAddress1 = 0;
	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c1.Init.OwnAddress2 = 0;
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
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
static void MX_I2C2_Init(void) {

	/* USER CODE BEGIN I2C2_Init 0 */

	/* USER CODE END I2C2_Init 0 */

	/* USER CODE BEGIN I2C2_Init 1 */

	/* USER CODE END I2C2_Init 1 */
	hi2c2.Instance = I2C2;
	hi2c2.Init.ClockSpeed = 400000;
	hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
	hi2c2.Init.OwnAddress1 = 0;
	hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c2.Init.OwnAddress2 = 0;
	hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c2) != HAL_OK) {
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
static void MX_TIM2_Init(void) {

	/* USER CODE BEGIN TIM2_Init 0 */

	/* USER CODE END TIM2_Init 0 */

	TIM_ClockConfigTypeDef sClockSourceConfig = { 0 };
	TIM_MasterConfigTypeDef sMasterConfig = { 0 };

	/* USER CODE BEGIN TIM2_Init 1 */

	/* USER CODE END TIM2_Init 1 */
	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 99;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = 999;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig)
			!= HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN TIM2_Init 2 */

	/* USER CODE END TIM2_Init 2 */

}

/**
 * @brief TIM3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM3_Init(void) {

	/* USER CODE BEGIN TIM3_Init 0 */

	/* USER CODE END TIM3_Init 0 */

	TIM_ClockConfigTypeDef sClockSourceConfig = { 0 };
	TIM_MasterConfigTypeDef sMasterConfig = { 0 };
	TIM_OC_InitTypeDef sConfigOC = { 0 };

	/* USER CODE BEGIN TIM3_Init 1 */

	/* USER CODE END TIM3_Init 1 */
	htim3.Instance = TIM3;
	htim3.Init.Prescaler = 0;
	htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim3.Init.Period = 4999;
	htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	if (HAL_TIM_Base_Init(&htim3) != HAL_OK) {
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig)
			!= HAL_OK) {
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 0;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3)
			!= HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN TIM3_Init 2 */

	/* USER CODE END TIM3_Init 2 */
	HAL_TIM_MspPostInit(&htim3);

}

/**
 * @brief USART1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART1_UART_Init(void) {

	/* USER CODE BEGIN USART1_Init 0 */

	/* USER CODE END USART1_Init 0 */

	/* USER CODE BEGIN USART1_Init 1 */

	/* USER CODE END USART1_Init 1 */
	huart1.Instance = USART1;
	huart1.Init.BaudRate = 115200;
	huart1.Init.WordLength = UART_WORDLENGTH_8B;
	huart1.Init.StopBits = UART_STOPBITS_1;
	huart1.Init.Parity = UART_PARITY_NONE;
	huart1.Init.Mode = UART_MODE_TX_RX;
	huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart1.Init.OverSampling = UART_OVERSAMPLING_16;
	if (HAL_UART_Init(&huart1) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART1_Init 2 */

	/* USER CODE END USART1_Init 2 */

}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
	GPIO_InitTypeDef GPIO_InitStruct = { 0 };
	/* USER CODE BEGIN MX_GPIO_Init_1 */

	/* USER CODE END MX_GPIO_Init_1 */

	/* GPIO Ports Clock Enable */
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOH_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);

	/*Configure GPIO pin : PC13 */
	GPIO_InitStruct.Pin = GPIO_PIN_13;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	/*Configure GPIO pin : PB12 */
	GPIO_InitStruct.Pin = GPIO_PIN_12;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	/* USER CODE BEGIN MX_GPIO_Init_2 */

	/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
uint16_t last_data = 0;
int flag = 0;
float a = 0.1f;
float kp = 0.06f;
float ki = 0.03f;
float err;
float integ = 0;
float kp_pos = 8.0f;
float angle_err;
int count = 4;
MPU_Data tmp_mpudata;
float dt = 0.005f;
float mpu_dir = -1.0f;
float rel_angle;
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM2) {
		//mpu读数
		count++;
		if (count >= 5) {
			count = 0;
			HAL_StatusTypeDef st1 = MPU_Read(&tmp_mpudata);
			if (st1 == HAL_OK) {
				angle_x = 0.02f*(atan2f(-tmp_mpudata.ay_g,-tmp_mpudata.az_g) * 57.2958f) +0.98f*(tmp_mpudata.gx_dps *dt +angle_x);
			    angle_y = 0.02f*(atan2f(tmp_mpudata.ax_g,sqrtf(tmp_mpudata.ay_g * tmp_mpudata.ay_g + tmp_mpudata.az_g *tmp_mpudata.az_g)) * 57.2958f) +0.98f*(tmp_mpudata.gy_dps *dt +angle_y);
			    angle_z +=tmp_mpudata.gz_dps *dt;
			}
		}

		//AS5600和电机控制
		uint16_t data;
		HAL_StatusTypeDef st = AS5600_Read(&data);

		if (st == HAL_OK) {
			//位置环

			mech_angle = data / 4096.0f * 6.2832f;
			rel_angle = mech_angle - center_angle;
			if(rel_angle >3.1415926f){
				rel_angle -=6.2832f;
			}
			else if(rel_angle <-3.1415926f){
				rel_angle+=6.2832f;
			}
			if(fabsf(rel_angle)>0.70f){
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 2500);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 2500);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 2500);
				Uq=0;
				integ = 0;
				last_data =data;

			}
			else{
			angle_err = mpu_dir * (0.0f - angle_x)/180*3.1415926f;
			aim_speed = kp_pos * angle_err;
			if (aim_speed > max_aim_speed) {
				aim_speed = max_aim_speed;
			} else if (aim_speed < min_aim_speed) {
				aim_speed = min_aim_speed;
			}

			//电场角度
			as5600_rad = (data - ZERO_OFFSET) * 6.2832f / 4096 * POLE_PAIRS;
			while (as5600_rad >= 6.2832f) {
				as5600_rad -= 6.2832f;
			}
			while (as5600_rad < 0) {
				as5600_rad += 6.2832f;
			}
			theta = as5600_rad + 1.5708f;
			if (theta > 6.2832f) {
				theta -= 6.2832f;
			}

			//速度环
			if (flag) {
				if (data - last_data > 2048) {
					speed = (data - last_data - 4096) / 4096.0f * 6.2832f
							/ 0.001f;
				} else if (data - last_data < -2048) {
					speed = (data - last_data + 4096) / 4096.0f * 6.2832f
							/ 0.001f;
				} else {
					speed = (data - last_data) / 4096.0f * 6.2832f / 0.001f;
				}
				LPF = LPF + a * (speed - LPF);
				err = aim_speed - LPF;
				integ += err * 0.001f;
//integ上下限
				if (integ > max_integ) {
					integ = max_integ;
				} else if (integ < min_integ) {
					integ = min_integ;
				}

				Uq = kp * err + ki * integ;
				//uq上下限
				if (Uq > max_Uq) {
					Uq = max_Uq;
					integ -= err * 0.001f;
				} else if (Uq < min_Uq) {
					Uq = min_Uq;
					integ -= err * 0.001f;
				}
			} else {
				flag = 1;
			}
			last_data = data;


			float da = 0.5f + Uq * sinf(theta);
			float db = 0.5f + Uq * sinf(theta - 2.0944f);
			float dc = 0.5f + Uq * sinf(theta + 2.0944f);
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, da * 5000);
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, db * 5000);
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, dc * 5000);

		}} else {
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 2500);
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 2500);
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 2500);
		}
	}
}
/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
	/* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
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
