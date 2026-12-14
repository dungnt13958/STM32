/*
 * robotConfi.h
 *
 *  Created on: Dec 12, 2026
 *      Author: nguye
 */

#ifndef INC_ROBOTDATA_H_
#define INC_ROBOTDATA_H_

#include <stdint.h>

#define MOTOR_PPR 374.0f
#define ROBOT_L 17.2f
#define WHEEL_R 3.25f
extern float dt;
extern uint32_t lastTick;
extern uint32_t now;
typedef struct robot_data_t
{
	float x, y; // pose
	float heading;
	float gyroZ_bias;
	uint32_t prevLeft, prevRight;
} robot_data_t;

typedef struct ctrlSig
{
	float v;
	float w;
	float dist;
	float angleError;
	uint32_t pwmLeft;
	uint32_t pwmRight;
} ctrlSig;
#endif /* INC_ROBOTDATA_H_ */
