/*
 * odometry.h
 *
 *  Created on: Dec 13, 2026
 *      Author: NTD
 */

#ifndef INC_ODOMETRY_H_
#define INC_ODOMETRY_H_
#include <math.h>
#include <stddef.h>
#include "robotData.h"
#include "main.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

void odomInit(robot_data_t* robot);
void odomUpdate(robot_data_t *robot, uint32_t leftPulse, uint32_t rightPulse);
#endif /* INC_ODOMETRY_H_ */
