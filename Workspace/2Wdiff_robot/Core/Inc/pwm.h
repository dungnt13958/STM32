/*
 * pwm.h
 *
 *  Created on: Dec 2, 2026
 *      Author: nguye
 */


#ifndef INC_PWM_H_
#define INC_PWM_H_
#include "stm32f4xx_hal.h"
#include "main.h"
#include "stm_pin.h"
#include "assert.h"
/*
 * PWM pins to TB6612 Driver for motors:
 * PB6: TIM4_CH1 for leftMotor
 * PB7: TM4_CH1 for rightMotor
 *
 * */
void motors_init(void);
void pwmSet_CH1(uint32_t pwm);
void pwmSet_CH2(uint32_t pwm);

#endif /* INC_PWM_H_ */
