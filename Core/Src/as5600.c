/*
 * as5600.c
 *
 *  Created on: Nov 23, 2026
 *      Author: 王科颜
 */

#include "as5600.h"
extern I2C_HandleTypeDef hi2c1;


#define AS5600_ADD (0x36 <<1)
#define AS5600_REG_ANGLE 0x0E


    void as5600_BusRecover(void){
	HAL_I2C_DeInit(&hi2c1);
	GPIO_InitTypeDef g = {0};
	g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
	g.Mode = GPIO_MODE_OUTPUT_OD;
	g.Pull = GPIO_NOPULL;
	g.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOB,&g);

	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);

	for(int i =0;i<9;i++){
		if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_7)==GPIO_PIN_SET){
			break;
		}
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
		HAL_Delay(1);
		HAL_GPIO_WritePin(GPIOB,GPIO_PIN_6,GPIO_PIN_SET);
		HAL_Delay(1);
	}
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_7,GPIO_PIN_RESET);
	HAL_Delay(1);
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_7,GPIO_PIN_SET);
	HAL_Delay(1);

	HAL_I2C_Init(&hi2c1);
}

HAL_StatusTypeDef AS5600_Read(uint16_t *data){
	HAL_StatusTypeDef st;
	uint8_t raw[2];
	st= HAL_I2C_Mem_Read(&hi2c1,AS5600_ADD, AS5600_REG_ANGLE,I2C_MEMADD_SIZE_8BIT, raw, 2, 100);
	if(st == HAL_OK){
		*data = (raw[0]<<8 | raw[1]) & 0x0FFF;
	}
	return st;

}
