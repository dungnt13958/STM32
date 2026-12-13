/*
 * stm_pin.c
 *
 *  Created on: Nov 20, 2026
 *      Author: nguye
 */
#include "stm_pin.h"
#include <assert.h>
void clock_en(GPIO_clockTypedef PORT)
{
	assert(PORT == GPIO_PORT_A || PORT == GPIO_PORT_B || PORT == GPIO_PORT_C || PORT == GPIO_PORT_D || PORT == GPIO_PORT_E || PORT == GPIO_PORT_H);
	RCC->AHB1ENR |= 1U << PORT;
	volatile uint32_t dummy = RCC->AHB1ENR;
	(void)dummy;
}
void pinMode_ex(GPIO_TypeDef *GPIOX, uint32_t pin, pinMode_typedef MODE, pinGPIO_typedef PULL)
{
	assert(GPIOX != NULL);
	assert(pin <= 15u);
	if (GPIOX != NULL && pin <= 15u)
		{
			uint32_t shift = 2u * pin;
			GPIOX->MODER &= ~(3u << shift);
			GPIOX->MODER |= ((uint32_t)MODE << shift);

			GPIOX->PUPDR &= ~(3u << shift);
			GPIOX->PUPDR |= ((uint32_t)PULL << shift);
		}
}
