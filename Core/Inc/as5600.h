/*
 * as5600.h
 *
 *  Created on: Nov 23, 2026
 *      Author: 王科颜
 */

#ifndef INC_AS5600_H_
#define INC_AS5600_H_

#include "main.h"

/*
*读取AS5600当前角度（原始值）
*读到的值储存在data里面，范围0-4095 （未换算成度）
*返回HAL_OK表示读取成功，其他表示I2C失败（失败时data不会被更改)
*/

HAL_StatusTypeDef AS5600_Read(uint16_t *data);
void as5600_BusRecover(void);



#endif /* INC_AS5600_H_ */
