/*
 * encoder.c
 *
 *  Created on: Nov 20, 2026
 *      Author: nguye
 */
#include "encoder.h"
#include "stm32f4xx_hal.h"
#include "main.h"
#include "assert.h"
#include "stm_pin.h"

static uint16_t rightPrevCnt = 0;
static int32_t rightPulseAcc = 0;

void timer2_init(void)
{
	RCC->APB1ENR |= 1u << 0u;
	volatile uint32_t dummy = RCC->APB1ENR;
	(void)dummy;

	TIM2->CR1 &= ~(1U << 0);

	TIM2->ARR = 0xFFFFFFFFU;

	TIM2->CCMR1 &= ~((3U << 0) | (3U << 8));
	TIM2->CCMR1 |=  ((1U << 0) | (1U << 8));
	TIM2->CCMR1 &= ~((0xFu << 4u)| (0xFu << 12u));

	TIM2->CCER &= ~((1U << 1) | (1U << 5));
	TIM2->CCER |=  ((1U << 0) | (1U << 4));

	TIM2->SMCR &= ~(7U << 0);
	TIM2->SMCR |=  (2U << 0);
	TIM2->CNT = 0;
	TIM2->CR1 |= (1U << 0);
}

void timer3_init(void)
{
	RCC->APB1ENR |= 1u << 1u;
	volatile uint32_t dummy = RCC->APB1ENR;
	(void)dummy;

	TIM3->CR1 &= ~(1U << 0);

	TIM3->ARR = 0xFFFFU;

	TIM3->CCMR1 &= ~((3U << 0) | (3U << 8));
	TIM3->CCMR1 |=  ((1U << 0) | (1U << 8));
	TIM3->CCMR1 &= ~((0xFu << 4u)| (0xFu << 12u));

	TIM3->CCER &= ~((1U << 1) | (1U << 5));
	TIM3->CCER |=  ((1U << 0) | (1U << 4));

	TIM3->SMCR &= ~(7U << 0);
	TIM3->SMCR |=  (2U << 0);
	TIM3->CNT = 0;
	rightPrevCnt = 0;
	rightPulseAcc = 0;
	TIM3->CR1 |= (1U << 0);
}


void leftEncoder_init(void)
{
	clock_en(GPIO_PORT_A);
	pinMode_ex(GPIOA, 0, AFF, PULLUP);
	pinMode_ex(GPIOA, 1, AFF, PULLUP);
	GPIOA->AFR[0] &= ~(0xFu << (4u * 0u));
	GPIOA->AFR[0] |= (1u << (4u * 0u));

	GPIOA->AFR[0] &= ~(0xFu << (4u * 1u));
	GPIOA->AFR[0] |= (1u << (4u * 1u));
	timer2_init();
}

void rightEncoder_init(void)
{
	clock_en(GPIO_PORT_A);
	pinMode_ex(GPIOA, 6, AFF, PULLUP);
	pinMode_ex(GPIOA, 7, AFF, PULLUP);
	GPIOA->AFR[0] &= ~(0xFu << (4u * 6u));
	GPIOA->AFR[0] |= (2u << (4u * 6u));

	GPIOA->AFR[0] &= ~(0xFu << (4u * 7u));
	GPIOA->AFR[0] |= (2u << (4u * 7u));
	timer3_init();
}

int32_t leftEncoder_getCount(void)
{
	return ((int32_t)TIM2->CNT) / 2;
}

int32_t rightEncoder_getCount(void)
{
	uint16_t currCnt = (uint16_t)TIM3->CNT;
	int16_t delta = (int16_t)(currCnt - rightPrevCnt);
	rightPrevCnt = currCnt;
	rightPulseAcc += (int32_t)delta;
	return rightPulseAcc / 2;
}

void leftEncoder_reset(void)
{
	TIM2->CNT = 0;
}

void rightEncoder_reset(void)
{
	TIM3->CNT = 0;
	rightPrevCnt = 0;
	rightPulseAcc = 0;
}

