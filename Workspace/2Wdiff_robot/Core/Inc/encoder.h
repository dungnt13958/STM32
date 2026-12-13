/*
 * encoder.h
 *
 *  Created on: Nov 20, 2026
 *      Author: nguye
 */

#ifndef INC_ENCODER_H_
#define INC_ENCODER_H_
#include "stm32f4xx_hal.h"
#include "main.h"
#include "stm_pin.h"

void timer2_init(void);
void timer3_init(void);
void leftEncoder_init(void);
void rightEncoder_init(void);
int32_t leftEncoder_getCount(void);
int32_t rightEncoder_getCount(void);
void leftEncoder_reset(void);
void rightEncoder_reset(void);



#endif /* INC_ENCODER_H_ */
