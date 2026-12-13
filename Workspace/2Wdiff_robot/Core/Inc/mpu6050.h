/*
 * mpu6050.h
 *
 *  Created on: Dec 10, 2026
 *      Author: nguye
 */

#ifndef INC_MPU6050_H_
#define INC_MPU6050_H_

#include "main.h"
#include "stm32f4xx_hal.h"
#include "assert.h"
#include "stm_pin.h"
#include "robotData.h"
#define MPU6050_ADDR         (0x68 << 1)
#define MPU6050_WHO_AM_I     0x75
#define MPU6050_SMPRT_DIV    0x19
#define MPU6050_CONFIG       0x1A
#define MPU6050_GYRO_CONFIG  0x1B
#define MPU6050_ACCEL_CONFIG 0x1C
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_PWR_MGMT_1   0x6B


typedef struct mpu6050_data_t
{
	float aX, aY, aZ;
	float gX, gY, gZ;
} mpu6050_data_t;

void mpu6050_i2c3_init(void);

uint8_t mpu6050_initConfig(void);

uint8_t read_mpu(mpu6050_data_t *mpu);
void mpu6050_update_heading(robot_data_t* robot, mpu6050_data_t* mpu);
void mpu6050_calibrate_gz(robot_data_t* robot, mpu6050_data_t *mpu);
#endif /* INC_MPU6050_H_ */
