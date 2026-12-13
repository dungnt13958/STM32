/*
 * robotConfi.h
 *
 *  Created on: Dec 12, 2026
 *      Author: nguye
 */

#ifndef INC_ROBOTDATA_H_
#define INC_ROBOTDATA_H_

#include <stdint.h>

typedef struct robot_data_t
{
	float x, y, z;
	float heading;
	float gyroZ_bias;
	uint32_t lastTick;
} robot_data_t;

#endif /* INC_ROBOTDATA_H_ */
