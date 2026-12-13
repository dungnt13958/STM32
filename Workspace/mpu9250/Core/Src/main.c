#include "stm32f401xe.h"
#include "MPU6050.h"
#include "robot_config.h"
mpu6050_data_t mpu;
robot_t robot;
heading_estimator_t heading;
int dt = 0;
int prev = 0;
int now = 0;
int msTick = 0;
uint32_t millis(void)
{
	return SysTick;
}

void SysTick_init(void)
{
	SysTick_Config(16000000/1000);
}

void SysTick_Handler(void)
{
	msTick++;
}
int main(void)
{
	Heading_TimerInit();
	Heading_Init(&heading, 0.0f);
	i2c3_init();
	while(MPU6050_init() != 0u);
	robot.heading = 0;
	while(1)
	{
		MPU6050_ReadAll(&mpu);
	}
}
