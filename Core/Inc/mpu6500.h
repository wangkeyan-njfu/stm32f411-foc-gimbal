/*
 * mpu6500.h
 *
 *  Created on: Nov 19, 2026
 *      Author: 王科颜
 */

#ifndef INC_MPU6500_H_
#define INC_MPU6500_H_

#include "main.h"

typedef struct{
	float ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps;
}MPU_Data;

HAL_StatusTypeDef MPU_Init(void);//mpu初始化：总线恢复，唤醒mpu，算出偏差，调用时须静止
HAL_StatusTypeDef MPU_Read(MPU_Data *p);//读一次mpu的数据，陀螺仪已减去偏差

#endif /* INC_MPU6500_H_ */
