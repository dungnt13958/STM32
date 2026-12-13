/*
 * stm_pin.h
 *
 *  Created on: Nov 20, 2026
 *      Author: nguye
 */

#ifndef INC_STM_PIN_H_
#define INC_STM_PIN_H_
#include "stm32f4xx_hal.h"
#include <assert.h>
typedef enum
{
	GPIO_PORT_A = 0U,
	GPIO_PORT_B = 1U,
	GPIO_PORT_C = 2U,
	GPIO_PORT_D = 3U,
	GPIO_PORT_E = 4U,
	GPIO_PORT_H = 7U
} GPIO_clockTypedef;

typedef enum
{
	INPUT  = 0U,
	OUTPUT = 1U,
	AFF    = 2U,
	ANALOG = 3U
} pinMode_typedef;

typedef enum
{
	NOPULL   = 0U,
	PULLUP   = 1U,
	PULLDOWN = 2U
} pinGPIO_typedef;

void clock_en(GPIO_clockTypedef PORT);
void pinMode_ex(GPIO_TypeDef *GPIOX, uint32_t pin, pinMode_typedef MODE, pinGPIO_typedef PULL);

#define _PINMODE_GET_MACRO(_1, _2, _3, _4, NAME, ...) NAME
#define _PINMODE_3(gpio, pin, mode)            pinMode_ex((gpio), (pin), (mode), NOPULL)
#define _PINMODE_4(gpio, pin, mode, pull)      pinMode_ex((gpio), (pin), (mode), (pull))
#define pinMode(...) \
    _PINMODE_GET_MACRO(__VA_ARGS__, _PINMODE_4, _PINMODE_3)(__VA_ARGS__)

#endif /* INC_STM_PIN_H_ */
