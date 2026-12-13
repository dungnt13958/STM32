/*
 * mpu6050.c
 *
 *  Created on: Dec 10, 2026
 *      Author: nguye
 */
#include "mpu6050.h"
#include <math.h>
I2C_HandleTypeDef hi2c3;

void mpu6050_i2c3_init(void)
{
    // 1. Cấu hình chân PA8 (SCL) và PC9 (SDA) ở chế độ AF Open-Drain
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_I2C3_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin       = GPIO_PIN_8;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull      = GPIO_PULLUP;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C3;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin       = GPIO_PIN_9;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // 2. Khởi tạo I2C3 (100 kHz Standard Mode)
    hi2c3.Instance             = I2C3;
    hi2c3.Init.ClockSpeed      = 100000;
    hi2c3.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c3.Init.OwnAddress1     = 0;
    hi2c3.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c3.Init.OwnAddress2     = 0;
    hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c3.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c3);
}

uint8_t mpu6050_initConfig(void)
{
	uint8_t check = 0, data = 0;
	HAL_Delay(50); // wait 50ms for module supply stability

	if (HAL_I2C_Mem_Read(&hi2c3, MPU6050_ADDR, MPU6050_WHO_AM_I, I2C_MEMADD_SIZE_8BIT, &check, 1, 100) != HAL_OK)
	{
		return 0;
	}

//	wake up MPU6050 (write 0x00 to 0x6B register)
	data = 0x00;
	HAL_I2C_Mem_Write(&hi2c3, MPU6050_ADDR, MPU6050_PWR_MGMT_1, 1, &data, 1, 100);

//	Turn on the DLPF ~44Hz
	data = 0x03;
	HAL_I2C_Mem_Write(&hi2c3, MPU6050_ADDR, MPU6050_CONFIG, 1, &data, 1, 100);

	data = 0x00;
	HAL_I2C_Mem_Write(&hi2c3, MPU6050_ADDR, MPU6050_ACCEL_CONFIG, 1, &data, 1, 100);
	HAL_I2C_Mem_Write(&hi2c3, MPU6050_ADDR, MPU6050_GYRO_CONFIG,  1, &data, 1, 100);

	return 1;
}

uint8_t read_mpu(mpu6050_data_t *mpu)
{
	if (mpu == NULL)
	{
		return 0;
	}
	uint8_t buf[14];
	if (HAL_I2C_Mem_Read(&hi2c3, MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT, buf, 14, 100) != HAL_OK)
	{
		return 0;
	}

	int16_t rawAx = (int16_t)((buf[0]  << 8) | buf[1]);
	int16_t rawAy = (int16_t)((buf[2]  << 8) | buf[3]);
	int16_t rawAz = (int16_t)((buf[4]  << 8) | buf[5]);
	int16_t rawGx = (int16_t)((buf[8]  << 8) | buf[9]);
	int16_t rawGy = (int16_t)((buf[10] << 8) | buf[11]);
	int16_t rawGz = (int16_t)((buf[12] << 8) | buf[13]);

	mpu->aX = rawAx / 16384.0f;
	mpu->aY = rawAy / 16384.0f;
	mpu->aZ = rawAz / 16384.0f;

	mpu->gX = rawGx / 131.0f;
	mpu->gY = rawGy / 131.0f;
	mpu->gZ = rawGz / 131.0f;

	return 1;
}


// Gọi 1 lần sau mpu6050_initConfig() khi xe đang ĐỨNG YÊN
void mpu6050_calibrate_gz(robot_data_t* robot, mpu6050_data_t *mpu)
{
    if (robot == NULL || mpu == NULL)
    {
        return;
    }
    float sum = 0.0f;
    const int samples = 300;
    for (int i = 0; i < samples; i++)
    {
        if (read_mpu(mpu))
        {
            sum += mpu->gZ;
        }
        HAL_Delay(2); // Tổng khoảng ~0.6 giây
    }
    robot->gyroZ_bias = sum / samples;
    robot->heading = 0.0f;
    robot->lastTick = HAL_GetTick();
}

// Gọi liên tục trong while(1)
void mpu6050_update_heading(robot_data_t* robot, mpu6050_data_t* mpu)
{
    if (robot == NULL || mpu == NULL)
    {
        return;
    }
    uint32_t now = HAL_GetTick();
    if (now - robot->lastTick >= 5) // Cập nhật mỗi 10 ms (100 Hz)
    {
        float dt = (now - robot->lastTick) / 1000.0f;
        robot->lastTick = now;

        if (read_mpu(mpu))
        {
            float gz = mpu->gZ - robot->gyroZ_bias;
            if (fabsf(gz) < 0.3f) gz = 0.0f; // Lọc nhiễu đứng yên (deadzone)

            robot->heading += gz * dt;

            // (Tùy chọn) Giữ góc trong khoảng [-180, +180]
            if (robot->heading > 180.0f)  robot->heading -= 360.0f;
            if (robot->heading < -180.0f) robot->heading += 360.0f;
        }
    }
}
