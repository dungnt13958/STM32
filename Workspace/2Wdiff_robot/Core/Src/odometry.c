/*
 * odometry.c
 *
 *  Created on: Dec 13, 2026
 *      Author: NTD
 */

#include "odometry.h"

#define DEG_TO_RAD      (M_PI / 180.0f)
#define DIST_PER_PULSE  ((2.0f * M_PI * WHEEL_R) / MOTOR_PPR)

static float prevThetaRad = 0.0f;

static float wrap_pi(float angle)
{
	while (angle >  M_PI) angle -= 2.0f * M_PI;
	while (angle < -M_PI) angle += 2.0f * M_PI;
	return angle;
}

void odomInit(robot_data_t *robot)
{
	if (robot == NULL) return;

	robot->x = 0.0f;
	robot->y = 0.0f;
	robot->heading = 0.0f;
	robot->prevLeft = 0;
	robot->prevRight = 0;
	prevThetaRad = 0.0f;
	lastTick = HAL_GetTick();
}

void odomUpdate(robot_data_t *robot, uint32_t leftPulse, uint32_t rightPulse)
{
	if (robot == NULL) return;

	int32_t dL = (int32_t)(leftPulse - robot->prevLeft);
	int32_t dR = (int32_t)(rightPulse - robot->prevRight);
	robot->prevLeft = leftPulse;
	robot->prevRight = rightPulse;

	float dsL = (float)dL * DIST_PER_PULSE;
	float dsR = (float)dR * DIST_PER_PULSE;
	float ds  = 0.5f * (dsL + dsR);

	float thetaRad = robot->heading * DEG_TO_RAD;
	float dTheta   = wrap_pi(thetaRad - prevThetaRad);
	float thetaMid = prevThetaRad + 0.5f * dTheta;
	prevThetaRad   = thetaRad;

	robot->x += ds * cosf(thetaMid);
	robot->y += ds * sinf(thetaMid);
}
