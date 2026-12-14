#include "encoder.h"
#include "stm_pin.h"
#include "main.h"
#include "pwm.h"
#include "mpu6050.h"
#include "robotData.h"
#include "odometry.h"
extern I2C_HandleTypeDef hi2c3;
volatile int32_t leftPulseCount = 0;
volatile int32_t rightPulseCount = 0;
//volatile uint8_t imuInitOk = 0;
volatile uint8_t imuReadOk = 0;
//volatile uint32_t i2cErr = 0;
//volatile uint8_t sclLevel = 0;
//volatile uint8_t sdaLevel = 0;
//volatile uint8_t i2cBusy = 0;

mpu6050_data_t mpu = {0};
robot_data_t robot = {0};
float dt = 0.0f;
uint32_t lastTick = 0;
uint32_t now = 0;
int main(void)
{
	HAL_Init();
	clock_en(GPIO_PORT_C);
	leftEncoder_init();
	rightEncoder_init();
	motors_init();
	pinMode(GPIOC, 0, OUTPUT);
	pinMode(GPIOC, 1, OUTPUT);
	pinMode(GPIOC, 2, OUTPUT);
	pinMode(GPIOC, 3, OUTPUT);

	GPIOC->ODR |= 1u << 1;
	GPIOC->ODR &= ~(1u << 0);
	GPIOC->ODR |= 1u << 2;
	GPIOC->ODR &= ~(1u << 3);

	mpu6050_i2c3_init();
	mpu6050_initConfig();
	mpu6050_calibrate_gz(&robot, &mpu);
	odomInit(&robot);

	pwmSet_CH1(200);
	pwmSet_CH2(200);
	while(1)
	{
		now = HAL_GetTick();
		if (now - lastTick >= 10)
		{
			dt = (now - lastTick) / 1000.0f;
			lastTick = now;

			leftPulseCount = leftEncoder_getCount();
			rightPulseCount = rightEncoder_getCount();
			mpu6050_update_heading(&robot, &mpu);
			odomUpdate(&robot, (uint32_t)leftPulseCount, (uint32_t)rightPulseCount);
		}
	}
}
