/*
 * mpu6500.c
 *
 *  Created on: Nov 19, 2026
 *      Author: 王科颜
 */

#include "mpu6500.h"

extern I2C_HandleTypeDef hi2c2;

#define MPU_ADDR (0x68 << 1)
#define REG_PWR_MGMT 0x6B
#define REG_DATA 0x3B     //数据起始地址

static float bias_x = 0, bias_y = 0, bias_z = 0;

HAL_StatusTypeDef MPU_Read(MPU_Data *p) {
	uint8_t raw[14];
	int16_t news[7];
	HAL_StatusTypeDef st;
	st = HAL_I2C_Mem_Read(&hi2c2, MPU_ADDR, REG_DATA,
	I2C_MEMADD_SIZE_8BIT, raw, 14, 2);
	if (st == HAL_OK) {
		for (int i = 0; i < 7; i++) {
			news[i] = (int16_t) ((raw[2 * i] << 8) | (raw[2 * i + 1]));
		}
		p->ax_g = news[0] / 16384.0f;
		p->ay_g = news[1] / 16384.0f;
		p->az_g = news[2] / 16384.0f;
		p->gx_dps = news[4] / 131.0f - bias_x;
		p->gy_dps = news[5] / 131.0f - bias_y;
		p->gz_dps = news[6] / 131.0f - bias_z;
	}
	return st;
}

static void MPU_BusRecover(void) {
	HAL_I2C_DeInit(&hi2c2);
	GPIO_InitTypeDef g = { 0 };
	g.Pin = GPIO_PIN_3 | GPIO_PIN_10;
	g.Mode = GPIO_MODE_OUTPUT_OD;
	g.Pull = GPIO_NOPULL;
	g.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOB, &g);

	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);

	for (int i = 0; i < 9; i++) {
		if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET) {
			break;
		}
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
		HAL_Delay(1);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
		HAL_Delay(1);
	}
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
	HAL_Delay(1);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
	HAL_Delay(1);

	HAL_I2C_Init(&hi2c2);
}

HAL_StatusTypeDef MPU_Init(void) {
	MPU_BusRecover();
	bias_x = 0;bias_y = 0; bias_z = 0;

	uint8_t wake = 0x00;
	HAL_StatusTypeDef st;
	MPU_Data data1;
	int count = 0;
	float sum_x = 0, sum_y = 0, sum_z = 0;
	st = HAL_I2C_Mem_Write(&hi2c2, MPU_ADDR, REG_PWR_MGMT, I2C_MEMADD_SIZE_8BIT,
			&wake, 1, 2);
	if (st == HAL_OK) {
		HAL_Delay(100); //启动后等待
		for (int j = 0; j < 500; j++) {
			if (MPU_Read(&data1) == HAL_OK) {
				sum_x += data1.gx_dps;
				sum_y += data1.gy_dps;
				sum_z += data1.gz_dps;
				count++;
			}
			HAL_Delay(2);
		}
		if (count == 0) {
			return HAL_ERROR;
		} else {
			bias_x = sum_x / count;
			bias_y = sum_y / count;
			bias_z = sum_z / count;
		}
	}
	return st;
}
