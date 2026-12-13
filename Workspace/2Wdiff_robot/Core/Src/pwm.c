/*
 * pwm.c
 *
 *  Created on: Dec 2, 2026
 *      Author: nguye
 */
#include "pwm.h"
#include "assert.h"
/*
 * PWM pins to TB6612 Driver for motors:
 * PB6: TIM4_CH1 for leftMotor
 * PB7: TM4_CH1 for rightMotor
 *
 * */

void motors_init(void)
{
	clock_en(GPIO_PORT_B);
	RCC->APB1ENR |= 1u << 2u;
//	PB6 PWM setup for the left motor
	pinMode_ex(GPIOB, 6, AFF, NOPULL);
	GPIOB->OTYPER &= ~(1u << 6u);
	GPIOB->AFR[0] &= ~(0xFu << (4u * 6u));
	GPIOB->AFR[0] |= (2u << (4u * 6u));

//	PB7 PWM setup for the right motor
	pinMode_ex(GPIOB,7 , AFF, NOPULL);
	GPIOB->OTYPER &= ~(1u << 7u);
	GPIOB->AFR[0] &= ~(0xFu << (4u * 7u));
	GPIOB->AFR[0] |= (2u << (4 * 7u));

//	Timer parameters setup for pwm-ing
	TIM4->CR1 &= ~(1u << 0);
	TIM4->PSC = 0u;
	TIM4->ARR = 999u;
	TIM4->CR1 |= 1u << 7;

	TIM4->CCMR1 &= ~((3u << 0) | (3u << 8) | (7u << 4) | (7u << 12));
	TIM4->CCMR1 |=  ((6U << 4) | (6U << 12) | (1U << 3) | (1U << 11));

	TIM4->CCER &= ~((1u << 1) | (1u << 5));
	TIM4->CCER |= ((1u << 0) | (1u << 4));

	TIM4->CCR1 = 0;
	TIM4->CCR2 = 0;
	TIM4->EGR |= (1u << 0);
	TIM4->CR1 |= (1u << 0);
//	The both motors should be ready for the PWM technique if program pass through this function
}

void pwmSet_CH1(uint32_t pwm)
{
	assert(pwm <= 1000);
	TIM4->CCR1 = pwm;
}

void pwmSet_CH2(uint32_t pwm)
{
	assert(pwm <= 1000);
	TIM4->CCR2 = pwm;
}
