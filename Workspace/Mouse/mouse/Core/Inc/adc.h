
#ifndef INC_ADC_H_
#define INC_ADC_H_

#include "stm32f411xe.h"
#include <stdint.h>

#define ADC_CH_SENFL  2U  // PA2
#define ADC_CH_SENL   3U  // PA3
#define ADC_CH_SENR   4U  // PA4
#define ADC_CH_SENFR  5U  // PA5

typedef struct {
    /* Giá trị hiệu chỉnh ánh sáng môi trường */
    volatile uint16_t final_val[4];

    /* Dữ liệu debug cho Live Expressions */
    volatile uint16_t raw_amb[4];
    volatile uint16_t raw_peak[4];
} ADC_Sensor;

extern ADC_Sensor adc;

void adc_begin(void);
void adc_update(void);

uint16_t adc_get_FL(void);
uint16_t adc_get_L(void);
uint16_t adc_get_R(void);
uint16_t adc_get_FR(void);

#endif
